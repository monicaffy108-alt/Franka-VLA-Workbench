# Copyright 2026 The RPent Authors. Apache-2.0.
"""Validated color-camera extrinsics for the native Franka backend."""

from pathlib import Path
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from robots.franka.runtime_config import load_easy_handeye_yaml

ROOT = Path(__file__).resolve().parents[2]


def load_native_calibrations(config: dict[str, Any], robot_ip: str) -> dict[str, dict]:
    """Load configured transforms and require identity/stream contracts for native use."""
    perception = config.get("perception", {})
    if perception.get("calibration_valid") is False:
        raise ValueError("Camera calibration is marked invalid")
    results = {}
    for role, filename in perception.get("calibration", {}).items():
        if role not in ("external", "wrist"):
            raise ValueError(f"Unknown calibrated camera role: {role}")
        path = Path(filename).expanduser()
        if not path.is_absolute():
            path = ROOT / path
        entry = load_easy_handeye_yaml(path)
        contract = entry.get("camera_contract")
        if not isinstance(contract, dict):
            raise ValueError(
                f"Native calibration {role} requires camera_contract metadata"
            )
        if entry.get("robot_ip") != robot_ip:
            raise ValueError(f"Calibration robot IP mismatch for {role}")
        params = entry["parameters"]
        if params.get("eye_on_hand") is not (role == "wrist"):
            raise ValueError(f"Calibration transform target mismatch for {role}")
        if params.get("robot_base_frame") != "franka_base_O":
            raise ValueError("Calibration must use libfranka O base coordinates")
        values = entry["transformation"]
        quaternion = np.array(
            [values[k] for k in ("qx", "qy", "qz", "qw")], dtype=float
        )
        translation = np.array([values[k] for k in ("x", "y", "z")], dtype=float)
        if (
            not np.isfinite(translation).all()
            or not np.isfinite(quaternion).all()
            or not np.isclose(np.linalg.norm(quaternion), 1, atol=1e-6)
        ):
            raise ValueError("Invalid calibrated translation/quaternion")
        matrix = np.eye(4)
        matrix[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
        matrix[:3, 3] = translation
        correction = entry.get("depth_correction")
        depth_offset_m = 0.0
        if correction is not None:
            if not isinstance(correction, dict):
                raise ValueError("depth_correction must be a mapping")
            depth_offset_m = float(correction.get("additive_offset_m", 0.0))
            if not np.isfinite(depth_offset_m) or abs(depth_offset_m) > 0.1:
                raise ValueError("depth_correction.additive_offset_m is invalid")
        expected_f_t_ee = entry.get("expected_F_T_EE")
        if role == "wrist":
            expected_f_t_ee = np.asarray(expected_f_t_ee, dtype=float)
            if expected_f_t_ee.shape != (4, 4):
                raise ValueError("Wrist calibration requires a 4x4 expected_F_T_EE")
            rotation = expected_f_t_ee[:3, :3]
            if (
                not np.isfinite(expected_f_t_ee).all()
                or not np.allclose(expected_f_t_ee[3], [0, 0, 0, 1], atol=1e-6, rtol=0)
                or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6, rtol=0)
                or not np.isclose(np.linalg.det(rotation), 1, atol=1e-6, rtol=0)
            ):
                raise ValueError("expected_F_T_EE must be a finite rigid transform")
        elif expected_f_t_ee is not None:
            raise ValueError("expected_F_T_EE is only valid for wrist calibration")
        results[role] = {
            "matrix": matrix,
            "contract": contract,
            "source": str(path),
            "expected_F_T_EE": expected_f_t_ee,
            "depth_offset_m": depth_offset_m,
        }
    return results


def validate_wrist_ee_contract(
    calibrations: dict[str, dict], expected_desk_tool: Any
) -> None:
    """Reject a wrist extrinsic when the configured flange-to-EE frame changed."""
    wrist = calibrations.get("wrist")
    if wrist is None:
        return
    if not isinstance(expected_desk_tool, dict):
        raise ValueError("Wrist calibration requires expected_desk_tool configuration")
    values = np.asarray(expected_desk_tool.get("transformation"), dtype=float)
    if values.shape != (16,) or not np.isfinite(values).all():
        raise ValueError("Wrist calibration requires expected_desk_tool.transformation")
    configured_f_t_ee = values.reshape(4, 4, order="F")
    if not np.allclose(configured_f_t_ee, wrist["expected_F_T_EE"], atol=1e-6, rtol=0):
        raise ValueError(
            "Wrist calibration F_T_EE mismatch; update the calibration for the "
            "configured Desk end-effector transform"
        )


def validate_camera_contract(camera: dict, calibration: dict) -> None:
    """Reject changed identity, intrinsics, resolution or rotated optical frame."""
    expected = calibration["contract"]
    for key in (
        "serial",
        "width",
        "height",
        "rotate_deg",
        "optical_frame",
        "distortion_model",
        "intrinsics_pixel_transform",
    ):
        if camera.get(key) != expected.get(key):
            raise ValueError(
                f"Camera calibration mismatch: {key}; recalibrate before use"
            )
    for key in ("K", "distortion"):
        actual, reference = (
            np.asarray(camera[key], dtype=float),
            np.asarray(expected[key], dtype=float),
        )
        if (
            actual.shape != reference.shape
            or not np.isfinite(actual).all()
            or not np.allclose(actual, reference, rtol=0, atol=1e-6)
        ):
            raise ValueError(
                f"Camera calibration mismatch: {key}; recalibrate before use"
            )
