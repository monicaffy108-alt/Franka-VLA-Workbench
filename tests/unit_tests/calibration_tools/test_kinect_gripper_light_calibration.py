# Copyright 2026 The RPent Authors. Apache-2.0.

import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "calibration_tools"))

import kinect_gripper_light_calibration as module  # noqa: E402


def test_joint_solver_recovers_camera_and_light_with_holdouts():
    K = np.array([[500.0, 0.0, 320.0], [0.0, 500.0, 240.0], [0.0, 0.0, 1.0]])
    truth = np.r_[
        Rotation.from_euler("xyz", [2.8, 0.1, -1.2]).as_rotvec(),
        [0.4, -0.5, 0.3],
        [0.01, -0.02, -0.09],
    ]
    records = []
    for index in range(12):
        pose = np.eye(4)
        pose[:3, :3] = Rotation.from_euler(
            "xyz", [0.05 * index, -0.03 * index, 0.08 * index]
        ).as_matrix()
        pose[:3, 3] = [0.3 + 0.01 * index, -0.08 + 0.012 * index, 0.2 + 0.006 * index]
        records.append(
            {
                "O_T_EE": pose.tolist(),
                "pixel": module.project(truth, pose, K).tolist(),
                "role": "fit" if index < 9 else "validation",
            }
        )
    seed = truth.copy()
    seed[3:6] += [0.01, -0.01, 0.005]
    seed[6:9] += [0.005, 0.004, -0.003]
    result = module.solve(records, K, seed)
    assert result["fit"]["rms_px"] < 1e-5
    assert result["validation"]["max_px"] < 1e-4
    assert np.allclose(result["p_ee_light_m"], truth[6:9], atol=1e-4)


def test_detector_prefers_prediction_near_matching_red_blob():
    image = np.zeros((100, 120, 3), dtype=np.uint8)
    image[10:20, 10:20] = [0, 0, 255]
    image[60:75, 80:95] = [0, 0, 220]
    found = module.detect_red_light(image, np.array([88.0, 68.0]))
    assert np.linalg.norm(np.array(found["selected"]["pixel"]) - [87, 67]) < 2


def test_joint_solver_supports_flipped_display_rows():
    K = np.array([[500.0, 0.0, 320.0], [0.0, 500.0, 180.0], [0.0, 0.0, 1.0]])
    truth = np.r_[
        Rotation.from_euler("xyz", [2.8, 0.1, -1.2]).as_rotvec(),
        [0.4, -0.5, 0.3],
        [0.01, -0.02, -0.09],
    ]
    records = []
    for index in range(12):
        pose = np.eye(4)
        pose[:3, :3] = Rotation.from_euler(
            "xyz", [0.05 * index, -0.03 * index, 0.08 * index]
        ).as_matrix()
        pose[:3, 3] = [0.3 + 0.01 * index, -0.08 + 0.012 * index, 0.2 + 0.006 * index]
        records.append(
            {
                "O_T_EE": pose.tolist(),
                "pixel": module.project(
                    truth,
                    pose,
                    K,
                    image_height=360,
                    pixel_transform="flip_y",
                ).tolist(),
                "role": "fit" if index < 9 else "validation",
            }
        )
    seed = truth.copy()
    seed[3:9] += 0.003
    result = module.solve(
        records,
        K,
        seed,
        image_height=360,
        pixel_transform="flip_y",
    )
    assert result["fit"]["rms_px"] < 1e-5
    assert result["validation"]["max_px"] < 1e-4
