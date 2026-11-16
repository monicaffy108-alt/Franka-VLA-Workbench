# Copyright 2026 The RPent Authors.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Offline eye-in-hand calibration for a wrist-mounted Franka camera.

The collector records ``O_T_EE`` (base-to-EE) and ``T_camera_board`` for a
board fixed in the workspace. This program estimates ``T_ee_camera``. RPent's
Franka runtime exposes ``O_T_EE`` as its TCP pose, so this is also the matrix
used to transform wrist-camera points through the current TCP pose.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np
import yaml
from common import (
    METHODS,
    Array,
    Record,
    check_camera,
    check_opencv,
    check_state,
    delta,
    errors,
    mean_pose,
    rigid_transform,
    stats,
    transform,
    write_json,
)
from scipy.spatial.transform import Rotation


def fit(
    base_ee_poses: Array, camera_board_poses: Array, method: str
) -> tuple[Array, Array, tuple[Array, Array]]:
    """Fit EE-to-camera and fixed base-to-board transforms for one method."""
    if method not in METHODS:
        raise ValueError("Unknown hand-eye method")
    if len(base_ee_poses) != len(camera_board_poses) or len(base_ee_poses) < 3:
        raise ValueError("Hand-eye fitting requires at least three paired poses")
    base_ee_poses = np.array([rigid_transform(p) for p in base_ee_poses])
    camera_board_poses = np.array([rigid_transform(p) for p in camera_board_poses])
    rotations = Rotation.from_matrix(
        base_ee_poses[0, :3, :3].T @ base_ee_poses[:, :3, :3]
    ).as_rotvec()
    if np.linalg.matrix_rank(rotations, tol=1e-6) < 2:
        raise ValueError(
            "Insufficient rotation excitation: rotate around at least two axes"
        )

    rotation, translation = cv2.calibrateHandEye(
        base_ee_poses[:, :3, :3],
        base_ee_poses[:, :3, 3],
        camera_board_poses[:, :3, :3],
        camera_board_poses[:, :3, 3],
        method=getattr(cv2, "CALIB_HAND_EYE_" + method),
    )
    ee_camera = np.eye(4)
    ee_camera[:3, :3], ee_camera[:3, 3] = rotation, translation.ravel()
    rigid_transform(ee_camera, f"{method} solution")
    base_board_poses = base_ee_poses @ ee_camera @ camera_board_poses
    base_board = mean_pose(base_board_poses)
    return ee_camera, base_board, errors(base_board_poses, base_board)


def load_samples(
    root: Path, arm: str, serial: str | None = None
) -> tuple[list[Path], list[Record], Array, Array]:
    """Load an eye-in-hand session and reject inconsistent input samples."""
    if arm not in ("left", "right", "single"):
        raise ValueError("Arm must be left, right, or single")
    files = sorted(root.glob("sample_*/sample.json"))
    samples = [json.loads(path.read_text(encoding="utf-8")) for path in files]
    if len(samples) < 10:
        raise ValueError(
            "At least ten samples are required for leave-one-out calibration"
        )
    reference = samples[0]
    expected_serial = serial or reference["camera"]["serial"]
    base_ee_poses, camera_board_poses = [], []
    for path, sample in zip(files, samples):
        if sample.get("calibration_mode") != "eye_in_hand" or sample.get("arm") != arm:
            raise ValueError(f"{path}: arm or calibration mode does not match")
        if (
            sample["camera"]["serial"] != expected_serial
            or sample["board"] != reference["board"]
        ):
            raise ValueError(f"{path}: camera serial or board definition changed")
        check_camera(sample["camera"], reference["camera"])
        for key in ("robot_before", "robot_after"):
            check_state(sample[key])
            if not np.allclose(
                sample[key]["F_T_EE"], reference["robot_before"]["F_T_EE"], atol=1e-8
            ):
                raise ValueError(f"{path}: end-effector frame changed")
        pose_key = f"T_{arm}_base_ee"
        base_ee = rigid_transform(sample[pose_key], str(path))
        if not np.allclose(base_ee, transform(sample["robot_before"]), atol=1e-8):
            raise ValueError(f"{path}: stored pose disagrees with robot_before")
        drift_m, drift_rad = delta(base_ee, transform(sample["robot_after"]))
        if drift_m > 0.001 or drift_rad > 0.005:
            raise ValueError(f"{path}: robot moved during image acquisition")
        image = cv2.imread(str(path.parent / "color.png"))
        if image is None or image.shape[:2] != (
            sample["camera"]["height"],
            sample["camera"]["width"],
        ):
            raise ValueError(f"{path}: missing image or incorrect image dimensions")
        if (
            sample["corners"] < 15
            or not np.isfinite(sample["reprojection_rms_px"])
            or not 0 <= sample["reprojection_rms_px"] <= 1
        ):
            raise ValueError(
                f"{path}: insufficient corners or excessive reprojection error"
            )
        base_ee_poses.append(base_ee)
        camera_board_poses.append(
            rigid_transform(sample["T_camera_board"], f"{path}: T_camera_board")
        )
    return files, samples, np.array(base_ee_poses), np.array(camera_board_poses)


def _yaml_payload(candidate: Record) -> Record:
    """Render the selected EE-to-camera candidate in RPent's YAML convention."""
    matrix = rigid_transform(candidate["T_ee_camera"], "candidate T_ee_camera")
    quaternion = Rotation.from_matrix(matrix[:3, :3]).as_quat()
    board = candidate.get("board", {})
    target_name = (
        "checkerboard" if board.get("type") == "checkerboard" else "charuco_board"
    )
    return {
        "parameters": {
            "eye_on_hand": True,
            "freehand_robot_movement": True,
            "robot_base_frame": "franka_base",
            "robot_effector_frame": "franka_ee_O_T_EE",
            "tracking_base_frame": "camera_color_optical_frame",
            "tracking_marker_frame": target_name,
        },
        "transformation": dict(
            zip(
                ("x", "y", "z", "qx", "qy", "qz", "qw"),
                map(float, np.r_[matrix[:3, 3], quaternion]),
            )
        ),
    }


def solve_session(root: Path, arm: str, serial: str | None = None) -> Record:
    """Solve one session and save its JSON report and untrusted candidate YAML."""
    files, samples, base_ee_poses, camera_board_poses = load_samples(root, arm, serial)
    serial = samples[0]["camera"]["serial"]
    report: Record = {
        "status": "candidate_requires_independent_validation",
        "arm": arm,
        "serial": serial,
        "calibration_mode": "eye_in_hand",
        "sample_count": len(samples),
        "source_hashes": {
            str(path.relative_to(root)): hashlib.sha256(path.read_bytes()).hexdigest()
            for path in files
        },
        "corners": [sample["corners"] for sample in samples],
        "board": samples[0]["board"],
        "image_reprojection_px": stats(
            [sample["reprojection_rms_px"] for sample in samples]
        ),
        "max_bracket_drift_mm": max(
            delta(transform(sample["robot_before"]), transform(sample["robot_after"]))[
                0
            ]
            for sample in samples
        )
        * 1000,
        "position_span_m": np.ptp(base_ee_poses[:, :3, 3], axis=0).tolist(),
        "rotation_excitation_singular_values": np.linalg.svd(
            Rotation.from_matrix(
                base_ee_poses[0, :3, :3].T @ base_ee_poses[:, :3, :3]
            ).as_rotvec(),
            compute_uv=False,
        ).tolist(),
        "methods": {},
    }
    for method in METHODS:
        try:
            ee_camera, base_board, residual = fit(
                base_ee_poses, camera_board_poses, method
            )
            held_translation, held_rotation, change_translation, change_rotation = (
                [],
                [],
                [],
                [],
            )
            for index in range(len(samples)):
                mask = np.arange(len(samples)) != index
                other, fixed, _ = fit(
                    base_ee_poses[mask], camera_board_poses[mask], method
                )
                predicted = base_ee_poses[index] @ other @ camera_board_poses[index]
                translation, rotation = errors(predicted[None], fixed)
                held_translation.append(translation[0])
                held_rotation.append(rotation[0])
                translation, rotation = errors(other[None], ee_camera)
                change_translation.append(translation[0])
                change_rotation.append(rotation[0])
            report["methods"][method] = {
                "T_ee_camera": ee_camera.tolist(),
                "T_base_board": base_board.tolist(),
                "training_translation_mm": stats(residual[0]),
                "training_rotation_deg": stats(residual[1]),
                "loo_translation_mm": stats(held_translation),
                "loo_rotation_deg": stats(held_rotation),
                "loo_camera_translation_change_mm": stats(change_translation),
                "loo_camera_rotation_change_deg": stats(change_rotation),
            }
        except (ValueError, cv2.error, np.linalg.LinAlgError) as error:
            report["methods"][method] = {"error": str(error)}
    valid = {
        key: value for key, value in report["methods"].items() if "error" not in value
    }
    if not valid:
        report["status"] = "failed"
        write_json(root / "wrist_quality_report.json", report)
        raise ValueError("All hand-eye methods failed; collect more varied rotations")
    selected = min(valid, key=lambda key: valid[key]["loo_translation_mm"]["rms"])
    report["selected_method"] = selected
    report["selection"] = (
        "Lowest leave-one-out translation RMS; candidate still requires independent validation"
    )
    result = valid[selected]
    candidate: Record = {
        "status": report["status"],
        "camera_serial": serial,
        "arm": arm,
        "calibration_mode": "eye_in_hand",
        "sample_count": len(samples),
        "selected_method": selected,
        "method": selected,
        "T_ee_camera": result["T_ee_camera"],
        "F_T_EE": samples[0]["robot_before"]["F_T_EE"],
        "camera_intrinsics": {
            key: samples[0]["camera"][key]
            for key in ("K", "distortion", "distortion_model", "width", "height")
        },
        "board": samples[0]["board"],
        "rpent_contract": (
            "T_ee_camera maps camera points into libfranka O_T_EE. RPent applies "
            "O_T_EE @ T_ee_camera for wrist back-projection."
        ),
    }
    candidate["easy_handeye_yaml"] = _yaml_payload(candidate)
    write_json(root / "wrist_quality_report.json", report)
    write_json(root / "wrist_candidate.json", candidate)
    (root / "wrist_candidate.yaml").write_text(
        yaml.safe_dump(candidate["easy_handeye_yaml"], sort_keys=False),
        encoding="utf-8",
    )
    return candidate


def main() -> None:
    """Solve a completed eye-in-hand collection session without robot access."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("--arm", choices=("left", "right", "single"), default="single")
    parser.add_argument("--camera-serial")
    parser.add_argument(
        "--yaml-output",
        type=Path,
        help="Optional explicit destination for the candidate YAML; never enables it.",
    )
    args = parser.parse_args()
    check_opencv()
    candidate = solve_session(args.session, args.arm, args.camera_serial)
    if args.yaml_output:
        args.yaml_output.parent.mkdir(parents=True, exist_ok=True)
        args.yaml_output.write_text(
            yaml.safe_dump(candidate["easy_handeye_yaml"], sort_keys=False),
            encoding="utf-8",
        )
    print(json.dumps(candidate, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
