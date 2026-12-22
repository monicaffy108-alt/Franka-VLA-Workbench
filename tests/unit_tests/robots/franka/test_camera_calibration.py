# Copyright 2026 The RPent Authors. Apache-2.0.
"""Calibrated Kinect optical-to-base contracts and native metadata integration."""

import copy
from pathlib import Path

import numpy as np
import pytest
import yaml

from robots.franka import runtime_config
from robots.franka.camera_calibration import (
    load_native_calibrations,
    validate_camera_contract,
    validate_wrist_ee_contract,
)
from robots.franka.native_backend import NativeBackend

ROOT = Path(__file__).resolve().parents[4]
CALIBRATION = ROOT / "robots/franka/config/calibration/kinect_v2_robot60_20261116.yaml"
WRIST_CALIBRATION = ROOT / "robots/franka/config/calibration/d405_robot60_20261105.yaml"


def configured():
    return {
        "perception": {
            "calibration_valid": True,
            "calibration": {"external": str(CALIBRATION)},
        }
    }


def configured_with_wrist():
    config = configured()
    config["perception"]["calibration"]["wrist"] = str(WRIST_CALIBRATION)
    return config


def _desk_tool(f_t_ee: np.ndarray) -> dict:
    return {"transformation": f_t_ee.flatten(order="F").tolist()}


def test_installed_transform_matches_rpent_optical_convention():
    from robots.franka.perception import _normalize_calibration

    raw = yaml.safe_load(CALIBRATION.read_text())
    native = load_native_calibrations(configured(), "172.16.0.60")["external"]
    perceived = _normalize_calibration(
        CALIBRATION, runtime_config.load_easy_handeye_yaml(CALIBRATION)
    )
    assert perceived["eye_on_hand"] is False
    assert perceived["base_frame"] == "franka_base_O"
    assert np.allclose(native["matrix"], perceived["matrix"])
    # A positive optical Z point must be multiplied by cam->base, not its inverse.
    camera_point = np.array([0.03, -0.02, 0.8, 1.0])
    assert np.allclose(
        native["matrix"] @ camera_point, perceived["matrix"] @ camera_point
    )
    assert not np.allclose(
        native["matrix"] @ camera_point, np.linalg.inv(native["matrix"]) @ camera_point
    )
    validate_camera_contract(raw["camera_contract"], native)
    assert native["depth_offset_m"] == pytest.approx(-0.011445692930637186)


@pytest.mark.parametrize(
    "key,value",
    [
        ("serial", "other"),
        ("rotate_deg", 270),
        ("width", 1920),
        ("optical_frame", "depth"),
        ("K", np.eye(3).tolist()),
        ("distortion", [0] * 5),
    ],
)
def test_stream_changes_rejected(key, value):
    item = load_native_calibrations(configured(), "172.16.0.60")["external"]
    camera = copy.deepcopy(item["contract"])
    camera[key] = value
    with pytest.raises(ValueError, match="mismatch"):
        validate_camera_contract(camera, item)


def test_robot_identity_rejected():
    with pytest.raises(ValueError, match="robot IP"):
        load_native_calibrations(configured(), "172.16.0.61")


def test_wrist_transform_uses_refined_translation_in_current_ee_frame():
    bundle = load_native_calibrations(configured_with_wrist(), "172.16.0.60")
    wrist = bundle["wrist"]
    f_t_ee = wrist["expected_F_T_EE"]
    refined_flange_t_camera = np.array(
        [
            [0.000796, -0.866025, -0.500000, 0.06276125421123951],
            [1.000000, 0.000690, 0.000398, -0.007611846387359548],
            [0.000000, -0.500000, 0.866025, 0.08595262825826754],
            [0.000000, 0.000000, 0.000000, 1.000000],
        ]
    )
    assert np.allclose(
        wrist["matrix"][:3, 3],
        [0.06276125421123951, -0.007611846387359548, -0.0880473667349423],
    )
    assert np.allclose(
        wrist["matrix"][:3, :3], refined_flange_t_camera[:3, :3], atol=5e-7
    )
    assert not np.allclose(wrist["matrix"], refined_flange_t_camera)

    point_camera = np.array([0.02, -0.01, 0.3, 1.0])
    assert np.allclose(
        f_t_ee @ wrist["matrix"] @ point_camera,
        refined_flange_t_camera @ point_camera,
        atol=5e-7,
    )
    validate_wrist_ee_contract(bundle, _desk_tool(f_t_ee))


def test_wrist_calibration_rejects_changed_desk_ee_frame():
    bundle = load_native_calibrations(configured_with_wrist(), "172.16.0.60")
    changed = np.array(bundle["wrist"]["expected_F_T_EE"], copy=True)
    changed[2, 3] += 0.001
    with pytest.raises(ValueError, match="F_T_EE mismatch"):
        validate_wrist_ee_contract(bundle, _desk_tool(changed))


def test_external_and_wrist_bundle_and_native_metadata(monkeypatch):
    from robots.franka.perception import _calibration_entry, load_calibration_bundle

    monkeypatch.setattr(
        runtime_config, "_robot_config_path", ROOT / "robots/franka/config/robot3.yaml"
    )
    bundle = load_calibration_bundle()
    assert "external" in bundle and "wrist" in bundle
    assert _calibration_entry(bundle, "wrist")["eye_on_hand"] is True
    backend = object.__new__(NativeBackend)
    backend.config = {"cameras": {"devices": {"external_1": {"type": "kinect2"}}}}
    backend.camera_urls = {"external": "offline"}
    backend._camera_roles = {"external": "external_1"}
    backend._camera_serials = {"external_1": "277805633947"}
    backend._camera_calibrations = load_native_calibrations(configured(), "172.16.0.60")
    monkeypatch.setattr(
        backend,
        "camera_frame",
        lambda role: (
            b"",
            copy.deepcopy(backend._camera_calibrations[role]["contract"]),
        ),
    )
    meta = backend.get_camera_meta()["cameras"]["external_1"]
    assert np.allclose(meta["extrinsic_cam2base"], bundle["external"]["matrix"])
    assert meta["extrinsic_cam2ee"] is None
    assert not meta["depth_enabled"]
