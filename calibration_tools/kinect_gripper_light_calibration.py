# Copyright 2026 The RPent Authors. Apache-2.0.
"""Calibrate a fixed Kinect from a wrist-mounted red status light.

The red light is treated as an unknown point rigidly attached to libfranka's
O_T_EE frame. Multiple robot poses jointly solve T_base_camera and p_ee_light
from RGB pixels only. Kinect depth at the emitting LED is intentionally unused.
"""

from __future__ import annotations

import argparse
import base64
import json
import time
import urllib.request
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

SCHEMA = "rpent.kinect_gripper_light_calibration.v1"


def decode_pose(state: dict[str, Any]) -> np.ndarray:
    """Decode libfranka's column-major O_T_EE."""
    pose = np.asarray(state["O_T_EE"], dtype=float).reshape(4, 4, order="F")
    if pose.shape != (4, 4) or not np.isfinite(pose).all():
        raise ValueError("Invalid O_T_EE")
    return pose


def detect_red_light(
    image: np.ndarray, predicted: np.ndarray | None = None
) -> dict[str, Any]:
    """Detect a compact saturated red emitter, optionally nearest a prediction."""
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    b, g, r = cv2.split(image)
    score = r.astype(np.int16) - np.maximum(b, g).astype(np.int16)
    mask = ((score > 45) & (r > 90) & (hsv[:, :, 1] > 120)).astype(np.uint8) * 255
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    count, labels, stats, centroids = cv2.connectedComponentsWithStats(mask)
    candidates = []
    for index in range(1, count):
        x, y, width, height, area = map(int, stats[index])
        if not 1 <= area <= 1500:
            continue
        center = np.asarray(centroids[index], dtype=float)
        distance = (
            float(np.linalg.norm(center - predicted)) if predicted is not None else None
        )
        candidates.append(
            {
                "label": index,
                "bbox": [x, y, width, height],
                "area": area,
                "pixel": center.tolist(),
                "max_red_score": int(score[labels == index].max()),
                "mean_hsv": hsv[labels == index].mean(0).tolist(),
                "prediction_distance_px": distance,
            }
        )
    if predicted is None:
        candidates.sort(
            key=lambda item: (item["max_red_score"], item["area"]), reverse=True
        )
    else:
        candidates.sort(
            key=lambda item: (item["prediction_distance_px"], -item["max_red_score"])
        )
    if not candidates:
        raise ValueError("No compact saturated red-light candidate")
    selected = candidates[0]
    if predicted is not None:
        if selected["prediction_distance_px"] > 50:
            raise ValueError("No red-light candidate within 50 px of prediction")
        col, row = np.rint(predicted).astype(int)
        radius = 14
        y0, y1 = max(0, row - radius), min(image.shape[0], row + radius + 1)
        x0, x1 = max(0, col - radius), min(image.shape[1], col + radius + 1)
        local_score = score[y0:y1, x0:x1]
        local_hsv = hsv[y0:y1, x0:x1]
        local_red = r[y0:y1, x0:x1]
        valid = (local_score > 25) & (local_red > 40) & (local_hsv[:, :, 1] > 80)
        rows, cols = np.nonzero(valid)
        if len(rows) >= 3:
            weights = np.maximum(local_score[valid], 1).astype(float)
            center = np.array(
                [
                    x0 + np.average(cols, weights=weights),
                    y0 + np.average(rows, weights=weights),
                ]
            )
            selected = {
                **selected,
                "pixel": center.tolist(),
                "prediction_distance_px": float(np.linalg.norm(center - predicted)),
                "center_method": "local_red_weighted_centroid",
                "center_support_pixels": int(len(rows)),
            }
    return {"selected": selected, "candidates": candidates, "mask": mask}


def project(
    params: np.ndarray,
    pose: np.ndarray,
    K: np.ndarray,
    *,
    image_height: int | None = None,
    pixel_transform: str = "identity",
) -> np.ndarray:
    """Project the EE light point into the displayed camera image."""
    base_camera = np.eye(4)
    base_camera[:3, :3] = Rotation.from_rotvec(params[:3]).as_matrix()
    base_camera[:3, 3] = params[3:6]
    point_base = pose[:3, :3] @ params[6:9] + pose[:3, 3]
    point_camera = base_camera[:3, :3].T @ (point_base - base_camera[:3, 3])
    if point_camera[2] <= 0:
        return np.array([1e6, 1e6])
    homogeneous = K @ point_camera
    pixel = homogeneous[:2] / homogeneous[2]
    if pixel_transform == "flip_y":
        if image_height is None or image_height <= 0:
            raise ValueError("flip_y projection requires image_height")
        pixel[1] = image_height - 1 - pixel[1]
    elif pixel_transform != "identity":
        raise ValueError("Unsupported intrinsics pixel transform")
    return pixel


def solve(
    records: list[dict[str, Any]],
    K: np.ndarray,
    seed: np.ndarray,
    *,
    image_height: int | None = None,
    pixel_transform: str = "identity",
) -> dict[str, Any]:
    """Jointly fit external camera pose and EE-fixed light point."""
    if len(records) < 9:
        raise ValueError("Need at least nine samples")
    poses = [np.asarray(item["O_T_EE"], dtype=float) for item in records]
    pixels = np.asarray([item["pixel"] for item in records], dtype=float)

    def residual(params: np.ndarray, indices: list[int]) -> np.ndarray:
        return np.concatenate(
            [
                project(
                    params,
                    poses[i],
                    K,
                    image_height=image_height,
                    pixel_transform=pixel_transform,
                )
                - pixels[i]
                for i in indices
            ]
        )

    fit_indices = [i for i, item in enumerate(records) if item["role"] == "fit"]
    validation_indices = [
        i for i, item in enumerate(records) if item["role"] == "validation"
    ]
    if len(fit_indices) < 6 or len(validation_indices) < 3:
        raise ValueError("Need at least six fit and three validation samples")
    result = least_squares(
        residual,
        seed,
        args=(fit_indices,),
        loss="soft_l1",
        f_scale=1.0,
        max_nfev=5000,
    )
    if not result.success or not np.isfinite(result.x).all():
        raise ValueError(f"Light calibration failed: {result.message}")
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_rotvec(result.x[:3]).as_matrix()
    matrix[:3, 3] = result.x[3:6]

    def metrics(indices: list[int]) -> dict[str, Any]:
        errors = np.linalg.norm(residual(result.x, indices).reshape(-1, 2), axis=1)
        return {
            "rms_px": float(np.sqrt(np.mean(errors**2))),
            "max_px": float(errors.max()),
            "values_px": errors.tolist(),
        }

    return {
        "T_base_camera": matrix.tolist(),
        "p_ee_light_m": result.x[6:9].tolist(),
        "fit": metrics(fit_indices),
        "validation": metrics(validation_indices),
        "optimizer": {
            "cost": float(result.cost),
            "optimality": float(result.optimality),
        },
    }


def load_json_url(url: str) -> dict[str, Any]:
    """Read one local camera JSON frame."""
    with urllib.request.urlopen(url, timeout=5) as response:
        return json.load(response)


def main() -> None:
    """Initialize, capture, or solve one persistent calibration session."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=("init", "capture", "solve", "status"))
    parser.add_argument("--session", type=Path, required=True)
    parser.add_argument("--camera-url", default="http://127.0.0.1:8766/raw/base")
    parser.add_argument("--state-json", type=Path)
    parser.add_argument("--role", choices=("fit", "validation"), default="fit")
    parser.add_argument("--pixel", nargs=2, type=float, metavar=("COL", "ROW"))
    parser.add_argument("--seed-calibration", type=Path)
    args = parser.parse_args()
    path = args.session / "session.json"
    if args.command == "init":
        if not args.seed_calibration:
            raise ValueError("init requires --seed-calibration")
        args.session.mkdir(parents=True, exist_ok=False)
        import yaml

        calibration = yaml.safe_load(args.seed_calibration.read_text())
        t = calibration["transformation"]
        matrix = np.eye(4)
        matrix[:3, :3] = Rotation.from_quat(
            [t["qx"], t["qy"], t["qz"], t["qw"]]
        ).as_matrix()
        matrix[:3, 3] = [t["x"], t["y"], t["z"]]
        camera = load_json_url(args.camera_url)
        data = {
            "schema": SCHEMA,
            "created_at_s": time.time(),
            "camera_url": args.camera_url,
            "camera": {
                key: camera[key]
                for key in (
                    "serial",
                    "width",
                    "height",
                    "K",
                    "distortion_model",
                    "distortion",
                    "optical_frame",
                    "rotate_deg",
                    "intrinsics_pixel_transform",
                )
            },
            "seed_T_base_camera": matrix.tolist(),
            "records": [],
        }
        path.write_text(json.dumps(data, indent=2))
        print(path)
        return
    data = json.loads(path.read_text())
    if args.command == "status":
        print(
            json.dumps(
                {
                    "records": len(data["records"]),
                    "roles": {
                        role: sum(x["role"] == role for x in data["records"])
                        for role in ("fit", "validation")
                    },
                },
                indent=2,
            )
        )
        return
    if args.command == "capture":
        if not args.state_json:
            raise ValueError("capture requires --state-json")
        camera = load_json_url(args.camera_url)
        image = cv2.imdecode(
            np.frombuffer(base64.b64decode(camera["png_b64"]), np.uint8),
            cv2.IMREAD_COLOR,
        )
        state = json.loads(args.state_json.read_text())
        pose = decode_pose(state)
        prediction = np.asarray(args.pixel, dtype=float) if args.pixel else None
        selected = detect_red_light(image, prediction)["selected"]
        index = len(data["records"]) + 1
        image_name = f"sample_{index:03d}.png"
        cv2.imwrite(str(args.session / image_name), image)
        data["records"].append(
            {
                "index": index,
                "role": args.role,
                "pixel": selected["pixel"],
                "detector": selected,
                "O_T_EE": pose.tolist(),
                "image": image_name,
                "captured_at_s": time.time(),
                "frame_number": camera["frame_number"],
            }
        )
        path.write_text(json.dumps(data, indent=2))
        print(json.dumps(data["records"][-1], indent=2))
        return
    seed_matrix = np.asarray(data["seed_T_base_camera"], dtype=float)
    # Conservative seed near the gripper body; both camera and point are refined.
    seed = np.r_[
        Rotation.from_matrix(seed_matrix[:3, :3]).as_rotvec(),
        seed_matrix[:3, 3],
        [0.0, 0.0, -0.08],
    ]
    result = solve(
        data["records"],
        np.asarray(data["camera"]["K"], dtype=float),
        seed,
        image_height=data["camera"]["height"],
        pixel_transform=data["camera"].get(
            "intrinsics_pixel_transform", "identity"
        ),
    )
    output = args.session / "result.json"
    output.write_text(json.dumps({"schema": SCHEMA, **result}, indent=2))
    print(output)


if __name__ == "__main__":
    main()
