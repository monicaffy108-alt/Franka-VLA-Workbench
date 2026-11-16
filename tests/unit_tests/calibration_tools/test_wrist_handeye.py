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
"""Offline tests for wrist camera hand-eye geometry."""

from __future__ import annotations

import argparse
import importlib
from pathlib import Path

import numpy as np
import pytest


@pytest.fixture(scope="module")
def modules():
    """Load calibration modules without accessing a physical robot or camera."""
    cv2 = pytest.importorskip("cv2")
    if not hasattr(cv2, "aruco") or not hasattr(cv2.aruco, "GridBoard"):
        pytest.skip("Calibration requires OpenCV aruco GridBoard support")
    pytest.importorskip("scipy")
    root = Path(__file__).resolve().parents[3] / "calibration_tools"
    import sys

    sys.path.insert(0, str(root))
    return (
        importlib.import_module("base_handeye_collect"),
        importlib.import_module("solve_wrist_handeye"),
    )


def _transform(rotation: np.ndarray, translation: list[float]) -> np.ndarray:
    result = np.eye(4)
    result[:3, :3] = rotation
    result[:3, 3] = translation
    return result


def test_eye_in_hand_fit_recovers_ee_camera(modules):
    """OpenCV inputs yield the EE-to-camera matrix used by RPent back-projection."""
    _, solver = modules
    rotation = solver.Rotation
    rng = np.random.default_rng(7)
    ee_camera = _transform(
        rotation.from_rotvec([0.5, -0.2, 0.3]).as_matrix(),
        [0.055, -0.032, 0.082],
    )
    base_board = _transform(
        rotation.from_rotvec([-0.3, 0.2, 0.5]).as_matrix(),
        [0.45, -0.12, 0.34],
    )
    base_ee, camera_board = [], []
    for _ in range(16):
        pose = _transform(
            rotation.from_rotvec(rng.normal(0, 0.8, 3)).as_matrix(),
            rng.uniform([-0.2, -0.3, 0.2], [0.4, 0.3, 0.7]),
        )
        base_ee.append(pose)
        camera_board.append(np.linalg.inv(ee_camera) @ np.linalg.inv(pose) @ base_board)

    solved, fixed, residual = solver.fit(
        np.array(base_ee), np.array(camera_board), "PARK"
    )

    assert np.allclose(solved, ee_camera, atol=1e-8)
    assert np.allclose(fixed, base_board, atol=1e-8)
    assert np.max(residual[0]) < 1e-7
    candidate = {
        "T_ee_camera": solved.tolist(),
        "board": {"type": "checkerboard"},
    }
    payload = solver._yaml_payload(candidate)
    assert payload["parameters"]["eye_on_hand"] is True
    assert payload["parameters"]["robot_effector_frame"] == "franka_ee_O_T_EE"
    assert payload["parameters"]["tracking_marker_frame"] == "checkerboard"


@pytest.mark.parametrize(
    "squares_x,squares_y,square_m", [(12, 9, 0.015), (8, 11, 0.029)]
)
def test_checkerboard_detection_uses_physical_square_scale(
    modules, tmp_path, squares_x, squares_y, square_m
):
    """Detect legacy and D405 targets using physical squares, not corner counts."""
    collector_module, _ = modules
    cv2 = pytest.importorskip("cv2")
    config = collector_module.CaptureConfig(
        "single",
        "camera",
        "http://127.0.0.1",
        ("reader",),
        squares_x=squares_x,
        squares_y=squares_y,
        square_m=square_m,
        board_type="checkerboard",
        calibration_mode="eye_in_hand",
    )
    collector = collector_module.Collector(config, tmp_path)
    board = np.zeros((squares_y * 100, squares_x * 100), dtype=np.uint8)
    for y in range(squares_y):
        for x in range(squares_x):
            if (x + y) % 2 == 0:
                board[y * 100 : (y + 1) * 100, x * 100 : (x + 1) * 100] = 255
    image = cv2.cvtColor(
        cv2.copyMakeBorder(board, 100, 100, 100, 100, cv2.BORDER_CONSTANT, value=127),
        cv2.COLOR_GRAY2BGR,
    )

    obj, img, ids, _, markers = collector.detect_points(image)

    count = (squares_x - 1) * (squares_y - 1)
    assert obj.shape == (count, 1, 3)
    assert img.shape == (count, 1, 2)
    assert len(ids) == count
    assert markers == 0
    assert obj[-1, 0, :2].tolist() == pytest.approx(
        [(squares_x - 2) * square_m, (squares_y - 2) * square_m]
    )
    assert config.board_metadata["inner_corners"] == [squares_x - 1, squares_y - 1]


def test_checkerboard_uses_classic_detector_before_sb(modules, tmp_path, monkeypatch):
    """A small board should not wait for exhaustive SB when classic succeeds."""
    collector_module, _ = modules
    cv2 = pytest.importorskip("cv2")
    config = collector_module.CaptureConfig(
        "single",
        "camera",
        "http://127.0.0.1",
        ("reader",),
        squares_x=8,
        squares_y=11,
        square_m=0.029,
        board_type="checkerboard",
    )
    board = np.zeros((11 * 40, 8 * 40), dtype=np.uint8)
    for y in range(11):
        for x in range(8):
            if (x + y) % 2 == 0:
                board[y * 40 : (y + 1) * 40, x * 40 : (x + 1) * 40] = 255
    image = cv2.cvtColor(
        cv2.copyMakeBorder(board, 80, 80, 80, 80, cv2.BORDER_CONSTANT, value=160),
        cv2.COLOR_GRAY2BGR,
    )

    def sb_should_not_run(*args, **kwargs):
        pytest.fail("Exhaustive SB must not run after a complete classic detection")

    monkeypatch.setattr(
        collector_module.cv2, "findChessboardCornersSB", sb_should_not_run
    )
    _, corners, _, _, _ = collector_module.Collector(config, tmp_path).detect_points(
        image
    )
    assert len(corners) == 70


def test_checkerboard_falls_back_to_sb(modules, tmp_path, monkeypatch):
    """SB remains available for images the classic detector cannot solve."""
    collector_module, _ = modules
    cv2 = pytest.importorskip("cv2")
    config = collector_module.CaptureConfig(
        "single",
        "camera",
        "http://127.0.0.1",
        ("reader",),
        squares_x=8,
        squares_y=11,
        square_m=0.029,
        board_type="checkerboard",
    )
    board = np.zeros((11 * 40, 8 * 40), dtype=np.uint8)
    for y in range(11):
        for x in range(8):
            if (x + y) % 2 == 0:
                board[y * 40 : (y + 1) * 40, x * 40 : (x + 1) * 40] = 255
    image = cv2.cvtColor(
        cv2.copyMakeBorder(board, 80, 80, 80, 80, cv2.BORDER_CONSTANT, value=160),
        cv2.COLOR_GRAY2BGR,
    )
    original = collector_module.cv2.findChessboardCornersSB
    calls = []

    def fallback(*args, **kwargs):
        calls.append(True)
        return original(*args, **kwargs)

    monkeypatch.setattr(
        collector_module.cv2, "findChessboardCorners", lambda *a, **kw: (False, None)
    )
    monkeypatch.setattr(collector_module.cv2, "findChessboardCornersSB", fallback)
    _, corners, _, _, _ = collector_module.Collector(config, tmp_path).detect_points(
        image
    )
    assert calls and len(corners) == 70


@pytest.mark.parametrize(
    "options,expected",
    [
        ([], ("charuco", "eye_to_hand", 6, 8, 0.025)),
        (["--profile", "d405"], ("checkerboard", "eye_in_hand", 8, 11, 0.029)),
        (
            [
                "--profile",
                "d405",
                "--squares-x",
                "9",
                "--squares-y",
                "12",
                "--square-m",
                "0.03",
                "--mode",
                "eye_to_hand",
            ],
            ("checkerboard", "eye_to_hand", 9, 12, 0.03),
        ),
        (
            [
                "--board",
                "checkerboard",
                "--squares-x",
                "12",
                "--squares-y",
                "9",
                "--square-m",
                "0.015",
            ],
            ("checkerboard", "eye_to_hand", 12, 9, 0.015),
        ),
    ],
)
def test_capture_profile_defaults_and_overrides(modules, options, expected):
    """D405 geometry is opt-in and does not override explicit CLI arguments."""
    collector_module, _ = modules
    parser = argparse.ArgumentParser()
    collector_module.add_arguments(parser)
    args = parser.parse_args(
        [
            "--arm",
            "single",
            "--camera-serial",
            "offline-camera",
            "--camera-url",
            "http://127.0.0.1:8765/raw/wrist",
            "--reader",
            "offline-reader",
            "--robot-ip",
            "192.0.2.1",
            *options,
        ]
    )
    config = collector_module.build_config(args)
    assert (
        config.board_type,
        config.calibration_mode,
        config.squares_x,
        config.squares_y,
        config.square_m,
    ) == expected
    assert config.camera_serial == "offline-camera"
    assert config.camera_url == "http://127.0.0.1:8765/raw/wrist"
