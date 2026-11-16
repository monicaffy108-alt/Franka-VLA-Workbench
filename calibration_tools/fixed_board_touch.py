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
"""Fixed-board calibration with read-only arm capture and monitored gripper closure."""

from __future__ import annotations

import argparse
import base64
import copy
import hashlib
import json
import logging
import os
import subprocess
import tempfile
import time
import urllib.request
from contextlib import contextmanager, nullcontext
from dataclasses import asdict
from pathlib import Path

import cv2
import numpy as np
from base_handeye_collect import CaptureConfig, Collector
from camera_geometry import CameraGeometry
from common import (
    check_camera,
    check_state,
    delta,
    rigid_transform,
    stats,
    transform,
    write_json,
)
from gripper_hold import (
    DEFAULT_PROFILE,
    DEFAULT_TOOL,
    GripperHold,
    closed,
    load_settings,
)

LOGGER = logging.getLogger(__name__)
TOUCH_THRESHOLDS_MM = {
    "fit": {"rms": 3, "max": 6},
    "validation": {"rms": 5, "max": 6},
}
TOUCH_THRESHOLD_COMPARISON = "le"


def touch_quality_passed(residuals: dict) -> bool:
    """Apply role-specific RMS gates and a 6 mm maximum-error gate."""
    return all(
        residuals[role]["rms"] <= limits["rms"]
        and residuals[role]["max"] <= limits["max"]
        for role, limits in TOUCH_THRESHOLDS_MM.items()
    )


DEFAULT_TIP = Path(__file__).resolve().parent / "config/robot60_closed_contact_A.json"
# Zero-based internal corner coordinates: x=0..6, y=0..9.
FIT_CORNERS = [
    (0, 0),
    (6, 0),
    (0, 9),
    (6, 9),
    (3, 0),
    (3, 9),
    (0, 2),
    (6, 2),
    (0, 7),
    (6, 7),
    (2, 4),
    (4, 5),
]
VALIDATION_CORNERS = [(0, 4), (6, 4), (3, 5), (1, 1), (5, 8), (3, 7)]


def atomic_json(path: Path, data: dict) -> None:
    """Replace a session manifest only after a complete finite JSON write."""
    fd, name = tempfile.mkstemp(prefix=".touch_", dir=path.parent)
    os.close(fd)
    try:
        write_json(Path(name), data)
        os.replace(name, path)
    finally:
        Path(name).unlink(missing_ok=True)


@contextmanager
def locked_session(root: Path):
    """Serialize CLI processes operating on an existing local session."""
    import fcntl

    if not (root / "session.json").is_file():
        raise ValueError("Session not found; run init first")
    with (root / ".lock").open("a") as handle:
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise ValueError("Another command is using this session") from error
        try:
            data = json.loads((root / "session.json").read_text())
            if data.get("schema") != "rpent.fixed_board_touch.v1":
                raise ValueError("Not a fixed-board touch session")
            yield data
        finally:
            fcntl.flock(handle, fcntl.LOCK_UN)


def load_tip(data: dict) -> tuple[np.ndarray, np.ndarray]:
    """Validate an explicitly identified closed-gripper point and its EE frame."""
    if (
        data.get("schema") != "rpent.contact_tip.v1"
        or data.get("required_gripper_state") != "fully_closed"
    ):
        raise ValueError("Expected a fully-closed contact-tip configuration")
    point = np.asarray(data["p_ee_tip_m"], dtype=float)
    if point.shape != (3,) or not np.isfinite(point).all():
        raise ValueError("p_ee_tip_m must be a finite 3-vector in meters")
    return point, rigid_transform(data["F_T_EE"], "tip F_T_EE")


def tip_position(state: dict, tip: dict) -> np.ndarray:
    """Transform the confirmed physical corner, refusing an altered EE definition."""
    check_state(state)
    point, expected = load_tip(tip)
    actual = np.asarray(state["F_T_EE"], dtype=float).reshape(4, 4, order="F")
    if not np.allclose(actual, expected, rtol=0, atol=1e-6):
        raise ValueError(
            "F_T_EE differs from the contact-A configuration; recalculate the tip offset"
        )
    pose = transform(state)
    return pose[:3, :3] @ point + pose[:3, 3]


def board_pitch(config: CaptureConfig, board: dict | None = None) -> np.ndarray:
    """Use independently measured X/Y pitches when recorded, otherwise nominal size."""
    pitch = np.asarray(
        (board or {}).get("pitch_xy_m", [config.square_m] * 2), dtype=float
    )
    if pitch.shape != (2,) or not np.isfinite(pitch).all() or np.any(pitch <= 0):
        raise ValueError(
            "Board pitch must contain two positive finite lengths in meters"
        )
    return pitch


def corner_point(
    corner: tuple[int, int], config: CaptureConfig, board: dict | None = None
) -> np.ndarray:
    """Convert an explicit zero-based inner-corner identity into board meters."""
    x, y = corner
    if not (0 <= x < config.squares_x - 1 and 0 <= y < config.squares_y - 1):
        raise ValueError("Corner out of range: x=0..6 and y=0..9 for this board")
    return np.r_[np.array([x, y]) * board_pitch(config, board), 0.0]


def refit_snapshot(snapshot: dict, config: CaptureConfig, board: dict) -> dict:
    """Recompute PnP from immutable pixel observations after measured geometry changes."""
    geometry = CameraGeometry(snapshot["camera"])
    nx, ny = config.squares_x - 1, config.squares_y - 1
    pixels = np.asarray(snapshot["points_px"], dtype=float)
    if pixels.shape != (nx * ny, 2) or not np.isfinite(pixels).all():
        raise ValueError("Snapshot does not contain the complete finite corner grid")
    obj = np.array(
        [corner_point((x, y), config, board) for y in range(ny) for x in range(nx)]
    )
    ok, rv, tv = cv2.solvePnP(
        obj, geometry.pnp_points(pixels), geometry.K, geometry.pnp_dist
    )
    if not ok:
        raise ValueError("Measured-board PnP failed")
    rotation = cv2.Rodrigues(rv)[0]
    if np.any((obj @ rotation.T + tv.ravel())[:, 2] <= 0):
        raise ValueError("Measured-board pose lies behind the camera")
    residual = np.linalg.norm(
        geometry.project(obj, rv, tv).reshape(-1, 2) - pixels, axis=1
    )
    error = stats(residual)
    if error["rms"] > 1:
        raise ValueError("Measured-board reprojection RMS exceeds 1 px")
    pose = np.eye(4)
    pose[:3, :3], pose[:3, 3] = rotation, tv.ravel()
    return {**snapshot, "T_camera_board": pose.tolist(), "reprojection_px": error}


def board_snapshot(config: CaptureConfig, root: Path) -> tuple[dict, bytes, bytes]:
    """Capture numbered raw-image corners and a distortion-aware board pose."""
    with urllib.request.urlopen(config.camera_url, timeout=5) as response:
        camera = json.load(response)
    return snapshot_from_camera(camera, config, root)


def snapshot_from_camera(
    camera: dict, config: CaptureConfig, root: Path
) -> tuple[dict, bytes, bytes]:
    """Detect a supplied raw frame; callers retain ownership of the input record."""
    camera = dict(camera)
    if (
        camera["serial"] != config.camera_serial
        or not 0 <= time.time() - camera["host_received_s"] <= 1
    ):
        raise ValueError("Wrong camera serial or stale camera frame")
    check_camera(camera, camera)
    png = base64.b64decode(camera.pop("png_b64"), validate=True)
    image = cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_COLOR)
    if image is None or image.shape[:2] != (camera["height"], camera["width"]):
        raise ValueError("Camera image dimensions disagree with metadata")
    geometry = CameraGeometry(camera)
    obj, pixels, ids, _, _ = Collector(config, root).detect_points(image)
    ok, rv, tv = cv2.solvePnP(
        obj, geometry.pnp_points(pixels), geometry.K, geometry.pnp_dist
    )
    if not ok:
        raise ValueError("Board PnP failed")
    rotation = cv2.Rodrigues(rv)[0]
    if np.any((obj.reshape(-1, 3) @ rotation.T + tv.ravel())[:, 2] <= 0):
        raise ValueError("Board pose lies behind the camera")
    residual = np.linalg.norm(
        geometry.project(obj, rv, tv).reshape(-1, 2) - pixels.reshape(-1, 2), axis=1
    )
    error = stats(residual)
    if error["rms"] > 1:
        raise ValueError(f"Board reprojection RMS {error['rms']:.3f} px exceeds 1 px")
    pose = np.eye(4)
    pose[:3, :3], pose[:3, 3] = rotation, tv.ravel()
    nx = config.squares_x - 1
    for ident, pixel in zip(ids, pixels.reshape(-1, 2)):
        label = f"{ident % nx},{ident // nx}"
        position = tuple(np.rint(pixel).astype(int))
        cv2.putText(
            image, label, position, cv2.FONT_HERSHEY_SIMPLEX, 0.33, (0, 0, 0), 2
        )
        cv2.putText(
            image, label, position, cv2.FONT_HERSHEY_SIMPLEX, 0.33, (0, 255, 255), 1
        )
    ok, annotated = cv2.imencode(".png", image)
    if not ok:
        raise ValueError("Cannot encode numbered board")
    return (
        {
            "camera": camera,
            "points_px": pixels.reshape(-1, 2).tolist(),
            "T_camera_board": pose.tolist(),
            "reprojection_px": error,
            "captured_at_s": time.time(),
        },
        png,
        annotated.tobytes(),
    )


def init_session(
    root: Path, config: CaptureConfig, tip_path: Path, robot_ip: str
) -> dict:
    """Create a fresh session after acquiring an unobstructed fixed-board image."""
    if root.exists():
        raise ValueError(
            "Output already exists; use another directory or continue the existing session"
        )
    tip = json.loads(tip_path.read_text())
    load_tip(tip)
    board, raw, numbered = board_snapshot(config, root)
    data = {
        "schema": "rpent.fixed_board_touch.v1",
        "robot_ip": robot_ip,
        "config": asdict(config),
        "tip": tip,
        "tip_source_sha256": hashlib.sha256(tip_path.read_bytes()).hexdigest(),
        "board": config.board_metadata,
        "reference": board,
        "touches": [],
        "generation": 0,
        "board_check": None,
    }
    root.mkdir(parents=True, exist_ok=False)
    try:
        (root / "board.png").write_bytes(raw)
        (root / "board_numbered.png").write_bytes(numbered)
        atomic_json(root / "session.json", data)
    except Exception:
        LOGGER.error("Incomplete initialization at %s; use a fresh directory", root)
        raise
    return data


def capture_touch(data: dict, corner: tuple[int, int], role: str, root: Path) -> dict:
    """Bracket a stationary manual contact with two read-only state measurements."""
    if role not in ("fit", "validation"):
        raise ValueError("Unknown touch role")
    config = CaptureConfig(**data["config"])
    obj = corner_point(corner, config, data["board"])
    if any(
        s["corner"] == list(corner) and not s.get("excluded") for s in data["touches"]
    ):
        raise ValueError(
            "Corner already recorded; exclude its previous touch before retrying"
        )
    reader = Collector(config, root)
    started = time.time()
    before = reader.read_state()
    p_before = tip_position(before, data["tip"])
    time.sleep(0.2)
    after = reader.read_state()
    p_after = tip_position(after, data["tip"])
    drift_m, drift_rad = delta(transform(before), transform(after))
    if time.time() - started > 3:
        raise ValueError("State capture exceeded 3 seconds")
    if (
        drift_m > 0.0005
        or drift_rad > 0.005
        or np.linalg.norm(p_before - p_after) > 0.0005
    ):
        raise ValueError("Contact moved during capture; stop and retry")
    return {
        "index": len(data["touches"]) + 1,
        "corner": list(corner),
        "role": role,
        "point_board_m": obj.tolist(),
        "point_base_m": ((p_before + p_after) / 2).tolist(),
        "before": before,
        "after": after,
        "captured_at_s": time.time(),
        "excluded": False,
    }


def check_board(data: dict, root: Path) -> dict:
    """Reject camera/board changes after touching; retain the original corner frame."""
    snapshot, raw, numbered = board_snapshot(CaptureConfig(**data["config"]), root)
    if "pitch_xy_m" in data["board"]:
        snapshot = refit_snapshot(
            snapshot, CaptureConfig(**data["config"]), data["board"]
        )
    reference = data["reference"]
    check_camera(snapshot["camera"], reference["camera"])
    residual = np.linalg.norm(
        np.asarray(snapshot["points_px"]) - np.asarray(reference["points_px"]), axis=1
    )
    result = stats(residual)
    if result["max"] > 2 or result["rms"] > 1:
        raise ValueError(
            "Camera/board moved or corner ordering changed; start a new session"
        )
    tag = f"board_check_{time.time_ns()}"
    (root / f"{tag}.png").write_bytes(raw)
    (root / f"{tag}_numbered.png").write_bytes(numbered)
    return {
        "generation": data["generation"],
        "corner_drift_px": result,
        "snapshot": snapshot,
        "image": f"{tag}.png",
    }


def rigid_fit(source: np.ndarray, target: np.ndarray) -> np.ndarray:
    """Fit a unit-scale proper rigid transform to non-collinear point pairs."""
    a, b = np.asarray(source, dtype=float), np.asarray(target, dtype=float)
    if (
        a.shape != b.shape
        or a.ndim != 2
        or a.shape[1] != 3
        or len(a) < 3
        or not np.isfinite([a, b]).all()
    ):
        raise ValueError("Need at least three finite paired 3D points")
    ac, bc = a.mean(0), b.mean(0)
    if (
        min(
            np.linalg.matrix_rank(a - ac, tol=1e-6),
            np.linalg.matrix_rank(b - bc, tol=1e-6),
        )
        < 2
    ):
        raise ValueError("Touch points are collinear or degenerate")
    u, _, vt = np.linalg.svd((a - ac).T @ (b - bc))
    rotation = vt.T @ u.T
    if np.linalg.det(rotation) < 0:
        vt[-1] *= -1
        rotation = vt.T @ u.T
    pose = np.eye(4)
    pose[:3, :3], pose[:3, 3] = rotation, bc - rotation @ ac
    return rigid_transform(pose, "T_base_board")


def apply(pose: np.ndarray, points: np.ndarray) -> np.ndarray:
    """Transform row-vector points without changing their units."""
    return points @ pose[:3, :3].T + pose[:3, 3]


def solve_session(data: dict) -> dict:
    """Solve external-camera pose with untouched validation points and no motion."""
    config = CaptureConfig(**data["config"])
    active = [s for s in data["touches"] if not s.get("excluded")]
    if len({tuple(s["corner"]) for s in active}) != len(active):
        raise ValueError("Duplicate active corner identities")
    if (
        not data["board_check"]
        or data["board_check"]["generation"] != data["generation"]
    ):
        raise ValueError(
            "Run check-board after the last touch/exclusion, with the arm out of view"
        )
    groups = {}
    for role, minimum in (
        ("fit", len(FIT_CORNERS)),
        ("validation", len(VALIDATION_CORNERS)),
    ):
        records = [s for s in active if s["role"] == role]
        if len(records) < minimum:
            raise ValueError(f"Need at least {minimum} distinct {role} corners")
        obj, base = [], []
        for sample in records:
            if sample.get("gripper_mode") == "automatic":
                target = sample["gripper_settings"]["position"]
                if not all(
                    closed(sample[key], target)
                    for key in ("gripper_before", "gripper_after")
                ):
                    raise ValueError(
                        "Stored touch lacks verified closed-gripper feedback"
                    )
            expected = corner_point(tuple(sample["corner"]), config, data["board"])
            if not np.allclose(sample["point_board_m"], expected, atol=1e-9, rtol=0):
                raise ValueError("Stored board point disagrees with corner identity")
            before = tip_position(sample["before"], data["tip"])
            after = tip_position(sample["after"], data["tip"])
            dm, dr = delta(transform(sample["before"]), transform(sample["after"]))
            if dm > 0.0005 or dr > 0.005 or np.linalg.norm(before - after) > 0.0005:
                raise ValueError("Stored touch contains robot motion")
            point = (before + after) / 2
            if not np.allclose(sample["point_base_m"], point, atol=1e-9, rtol=0):
                raise ValueError("Stored touch point disagrees with robot states")
            obj.append(expected)
            base.append(point)
        obj, base = np.asarray(obj), np.asarray(base)
        rigid_fit(obj, base)  # Validate rank for each independent set.
        groups[role] = (obj, base)
    obj, base = groups["fit"]
    # Require broad support in both grid directions, not a tiny local cluster.
    if np.any(
        np.ptp(obj[:, :2], axis=0)
        < np.array([config.squares_x - 2, config.squares_y - 2])
        * board_pitch(config, data["board"])
        * 0.5
    ):
        raise ValueError("Fit corners must span at least half of both board dimensions")
    base_board = rigid_fit(obj, base)
    camera_board = rigid_transform(
        data["reference"]["T_camera_board"], "T_camera_board"
    )
    base_camera = rigid_transform(
        base_board @ np.linalg.inv(camera_board), "T_base_camera"
    )
    residuals = {
        role: stats(np.linalg.norm(apply(base_board, a) - b, axis=1) * 1000)
        for role, (a, b) in groups.items()
    }
    # Validation points never participate in fitting or tuning the transform.
    passed = touch_quality_passed(residuals)
    return {
        "schema": "rpent.fixed_board_touch_result.v1",
        "status": "candidate_passed_touch_checks"
        if passed
        else "rejected_touch_residuals",
        "quality_passed": passed,
        "thresholds_mm": copy.deepcopy(TOUCH_THRESHOLDS_MM),
        "threshold_comparison": TOUCH_THRESHOLD_COMPARISON,
        "residuals_mm": residuals,
        "camera_serial": config.camera_serial,
        "robot_ip": data["robot_ip"],
        "arm": config.arm,
        "calibration_mode": "fixed_board_tcp_touch",
        "T_base_camera": base_camera.tolist(),
        "T_camera_base": np.linalg.inv(base_camera).tolist(),
        "T_base_board": base_board.tolist(),
        "T_camera_board": camera_board.tolist(),
        "tip": data["tip"],
        "board": data["board"],
        "camera_intrinsics": {
            k: data["reference"]["camera"][k]
            for k in ("K", "distortion", "distortion_model", "width", "height")
        },
        "counts": {role: len(a) for role, (a, _) in groups.items()},
        "touch_records": [
            {"index": s["index"], "corner": s["corner"], "role": s["role"]}
            for s in active
        ],
        "board_check": data["board_check"],
        "board_reprojection_px": data["reference"].get("reprojection_px"),
        "convention": "T_A_B maps B to A; camera is color optical frame; distances in meters",
        "scope": "Known TCP offset used, not re-estimated. Board-plane holdouts do not validate off-plane/depth accuracy.",
        "gripper_closure": {
            "modes": sorted({s.get("gripper_mode", "manual") for s in active}),
            "automatic_feedback_recorded": all(
                s.get("gripper_mode") == "automatic" and "gripper_after" in s
                for s in active
            ),
        },
        "controller_configuration_changed": False,
    }


def main() -> None:
    """Run explicit, resumable manual acquisition commands against one session."""
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    init = sub.add_parser("init", help="Capture fixed board and save numbered corners")
    init.add_argument("--session", type=Path, required=True)
    init.add_argument("--robot-ip", default="172.16.0.60")
    init.add_argument(
        "--reader",
        type=Path,
        default=Path(__file__).resolve().parents[1]
        / "build/calibration_tools/read_franka_state",
    )
    init.add_argument("--camera-url", default="http://127.0.0.1:8766/raw/base")
    init.add_argument("--camera-serial", default="277805633947")
    init.add_argument("--tip-config", type=Path, default=DEFAULT_TIP)
    for name in ("touch", "guided", "check-board", "solve", "status", "exclude"):
        command = sub.add_parser(name)
        command.add_argument("--session", type=Path, required=True)
        if name in ("guided", "touch"):
            command.add_argument(
                "--gripper-mode",
                choices=("automatic", "manual"),
                default="automatic",
                help="Automatic closes/monitors the gripper; manual explicitly disables commands",
            )
            command.add_argument("--gripper-tool", type=Path, default=DEFAULT_TOOL)
            command.add_argument(
                "--gripper-profile", type=Path, default=DEFAULT_PROFILE
            )
        if name == "touch":
            command.add_argument(
                "--corner", type=int, nargs=2, required=True, metavar=("X", "Y")
            )
            command.add_argument("--role", choices=("fit", "validation"), default="fit")
        elif name == "exclude":
            command.add_argument("--index", type=int, required=True)
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO)
    try:
        if args.command == "init":
            config = CaptureConfig(
                "single",
                args.camera_serial,
                args.camera_url,
                (str(args.reader.resolve()), args.robot_ip),
                squares_x=8,
                squares_y=11,
                square_m=0.029,
                board_type="checkerboard",
            )
            init_session(args.session, config, args.tip_config, args.robot_ip)
            LOGGER.info(
                "Open %s; use those numbered inner corners, not paper edges",
                args.session / "board_numbered.png",
            )
            return
        with locked_session(args.session) as data:
            manifest = args.session / "session.json"
            if args.command == "status":
                print(
                    json.dumps(
                        {
                            "session": str(args.session),
                            "touches": [
                                {
                                    k: s[k]
                                    for k in ("index", "corner", "role", "excluded")
                                }
                                for s in data["touches"]
                            ],
                            "board_checked_after_touches": bool(
                                data["board_check"]
                                and data["board_check"]["generation"]
                                == data["generation"]
                            ),
                        },
                        indent=2,
                    )
                )
            elif args.command in ("touch", "guided"):
                plan = (
                    [(args.role, tuple(args.corner))]
                    if args.command == "touch"
                    else [
                        (role, c)
                        for role, corners in (
                            ("fit", FIT_CORNERS),
                            ("validation", VALIDATION_CORNERS),
                        )
                        for c in corners
                    ]
                )
                guard = (
                    GripperHold(
                        args.gripper_tool,
                        load_settings(args.gripper_profile),
                        args.session,
                    )
                    if args.gripper_mode == "automatic"
                    else nullcontext(None)
                )
                with guard as hold:
                    for role, corner in plan:
                        existing = next(
                            (
                                s
                                for s in data["touches"]
                                if s["corner"] == list(corner) and not s.get("excluded")
                            ),
                            None,
                        )
                        if args.command == "guided" and existing:
                            if existing["role"] != role:
                                raise ValueError(
                                    f"Corner {corner} has role {existing['role']}; exclude it before guided capture"
                                )
                            continue
                        while True:
                            if hold is not None:
                                hold.check()
                            message = f"夹爪保持闭合，用 A 点轻触编号 {corner} ({role})，停稳后按 Enter；q 退出："
                            answer = (
                                hold.prompt(message)
                                if hold is not None
                                else input(message)
                            )
                            if answer.strip().lower() == "q":
                                return
                            gripper_before = hold.check() if hold is not None else None
                            try:
                                sample = capture_touch(data, corner, role, args.session)
                            except (
                                ValueError,
                                OSError,
                                subprocess.SubprocessError,
                            ) as error:
                                LOGGER.warning("未记录：%s；修正后重试", error)
                                if args.command != "guided":
                                    raise
                                continue
                            if hold is not None:
                                sample["gripper_settings"] = dict(hold.settings)
                                sample["gripper_before"] = gripper_before
                                sample["gripper_after"] = hold.check()
                            sample["gripper_mode"] = args.gripper_mode
                            data["touches"].append(sample)
                            data["generation"] += 1
                            data["board_check"] = None
                            atomic_json(manifest, data)
                            LOGGER.info("Saved touch %d: %s", sample["index"], corner)
                            break
                LOGGER.info(
                    "Move arm out of view manually; keep board/camera fixed, then run check-board and solve"
                )
            elif args.command == "exclude":
                sample = next(
                    (
                        s
                        for s in data["touches"]
                        if s["index"] == args.index and not s.get("excluded")
                    ),
                    None,
                )
                if sample is None:
                    raise ValueError("Active touch index not found")
                sample["excluded"] = True
                data["generation"] += 1
                data["board_check"] = None
                atomic_json(manifest, data)
            elif args.command == "check-board":
                data["board_check"] = None
                atomic_json(manifest, data)
                data["board_check"] = check_board(data, args.session)
                atomic_json(manifest, data)
                LOGGER.info("Board/camera consistency check passed")
            elif args.command == "solve":
                result = solve_session(data)
                result["source_session_sha256"] = hashlib.sha256(
                    manifest.read_bytes()
                ).hexdigest()
                output = args.session / f"touch_result_{time.time_ns()}.json"
                write_json(output, result)
                LOGGER.info("%s: %s", result["status"], output)
                if not result["quality_passed"]:
                    raise ValueError(
                        "Touch residuals exceeded thresholds; inspect report, exclude and repeat bad touches"
                    )
    except (
        ValueError,
        OSError,
        KeyError,
        cv2.error,
        subprocess.SubprocessError,
    ) as error:
        parser.exit(2, f"Error: {error}\n")
    except (KeyboardInterrupt, EOFError):
        LOGGER.info("Stopped; saved touches are retained")


if __name__ == "__main__":
    main()
