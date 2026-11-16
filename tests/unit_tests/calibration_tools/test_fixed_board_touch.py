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
"""Offline regression tests for fixed-board manual TCP touch calibration."""

import base64
import copy
import importlib
import io
import json
from dataclasses import asdict
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation


@pytest.fixture
def module(monkeypatch):
    cv2 = pytest.importorskip("cv2")
    if not hasattr(cv2, "aruco"):
        pytest.skip("Collector needs OpenCV aruco")
    monkeypatch.syspath_prepend(
        str(Path(__file__).resolve().parents[3] / "calibration_tools")
    )
    return importlib.import_module("fixed_board_touch")


def pose(rv, t):
    value = np.eye(4)
    value[:3, :3] = Rotation.from_rotvec(rv).as_matrix()
    value[:3, 3] = t
    return value


def state_for_tip(point, rv, tip):
    rotation = Rotation.from_rotvec(rv).as_matrix()
    ee = pose(rv, point - rotation @ np.array(tip["p_ee_tip_m"]))
    return {
        "O_T_EE": ee.flatten(order="F").tolist(),
        "F_T_EE": np.array(tip["F_T_EE"]).flatten(order="F").tolist(),
        "dq": [0.0] * 7,
        "robot_mode": 1,
        "has_errors": False,
    }


@pytest.fixture
def synthetic(module):
    tip = json.loads(module.DEFAULT_TIP.read_text())
    config = module.CaptureConfig(
        "single",
        "test-camera",
        "http://offline",
        ("reader",),
        squares_x=8,
        squares_y=11,
        square_m=0.029,
        board_type="checkerboard",
    )
    base_board = pose([0.2, -0.1, 0.3], [0.4, -0.12, 0.15])
    camera_board = pose([0.1, 0.2, -0.05], [-0.08, -0.1, 0.65])
    data = {
        "schema": "rpent.fixed_board_touch.v1",
        "config": asdict(config),
        "tip": tip,
        "robot_ip": "192.0.2.1",
        "board": config.board_metadata,
        "reference": {
            "T_camera_board": camera_board.tolist(),
            "camera": {
                "K": [[800, 0, 320], [0, 800, 240], [0, 0, 1]],
                "distortion": [0] * 5,
                "distortion_model": "distortion.brown_conrady",
                "width": 640,
                "height": 480,
            },
        },
        "generation": 9,
        "board_check": {"generation": 9},
        "touches": [],
    }
    for role, corners in [
        ("fit", module.FIT_CORNERS),
        ("validation", module.VALIDATION_CORNERS),
    ]:
        for corner in corners:
            obj = module.corner_point(corner, config)
            point = base_board[:3, :3] @ obj + base_board[:3, 3]
            index = len(data["touches"])
            state = state_for_tip(
                point, [0.03 * index, -0.04 * index, 0.02 * index], tip
            )
            data["touches"].append(
                {
                    "index": index + 1,
                    "corner": list(corner),
                    "role": role,
                    "point_board_m": obj.tolist(),
                    "point_base_m": point.tolist(),
                    "before": copy.deepcopy(state),
                    "after": copy.deepcopy(state),
                    "excluded": False,
                }
            )
    return data, base_board, np.linalg.inv(camera_board)


def test_solve_recovers_camera_transform_with_rotated_offset(module, synthetic):
    data, base_board, board_camera = synthetic
    result = module.solve_session(data)
    assert result["quality_passed"]
    assert np.allclose(result["T_base_camera"], base_board @ board_camera, atol=1e-9)
    assert np.allclose(
        np.array(result["T_camera_base"]) @ result["T_base_camera"], np.eye(4)
    )
    assert result["residuals_mm"]["validation"]["max"] < 1e-8
    assert result["counts"] == {"fit": 12, "validation": 6}
    assert result["tip"]["p_ee_tip_m"] == data["tip"]["p_ee_tip_m"]


def test_touch_plan_has_eighteen_unique_corners(module):
    plan = module.FIT_CORNERS + module.VALIDATION_CORNERS
    assert len(module.FIT_CORNERS) == 12
    assert len(module.VALIDATION_CORNERS) == 6
    assert len(plan) == len(set(plan)) == 18


def shift_touch(data, index, delta):
    sample = data["touches"][index]
    sample["point_base_m"] = (np.array(sample["point_base_m"]) + delta).tolist()
    for key in ("before", "after"):
        for axis in range(3):
            sample[key]["O_T_EE"][12 + axis] += delta[axis]


def test_validation_never_refits_result(module, synthetic):
    data, _, _ = synthetic
    baseline = module.solve_session(data)
    shift_touch(data, len(module.FIT_CORNERS), np.array([0.01, 0, 0]))
    result = module.solve_session(data)
    assert not result["quality_passed"]
    assert np.allclose(result["T_base_camera"], baseline["T_base_camera"])
    assert result["residuals_mm"]["validation"]["max"] == pytest.approx(10)


@pytest.mark.parametrize(
    "failure,match",
    [
        ("ee", "F_T_EE"),
        ("motion", "motion"),
        ("duplicate", "Duplicate"),
        ("excluded", "at least 12"),
        ("unchecked", "check-board"),
        ("stale", "check-board"),
        ("tamper", "disagrees"),
    ],
)
def test_invalid_session_rejected(module, synthetic, failure, match):
    data, _, _ = synthetic
    if failure == "ee":
        data["touches"][0]["before"]["F_T_EE"][14] += 0.001
    elif failure == "motion":
        data["touches"][0]["after"]["O_T_EE"][12] += 0.002
    elif failure == "duplicate":
        data["touches"][1]["corner"] = data["touches"][0]["corner"]
    elif failure == "excluded":
        data["touches"][0]["excluded"] = True
    elif failure == "unchecked":
        data["board_check"] = None
    elif failure == "stale":
        data["generation"] += 1
    elif failure == "tamper":
        data["touches"][0]["point_base_m"][0] += 0.01
    with pytest.raises(ValueError, match=match):
        module.solve_session(data)


def test_collinear_points_rejected(module):
    points = np.array([[0, 0, 0], [0.029, 0, 0], [0.058, 0, 0]])
    with pytest.raises(ValueError, match="collinear"):
        module.rigid_fit(points, points)


def test_capture_only_reads_and_rejects_ee_mismatch(
    module, synthetic, monkeypatch, tmp_path
):
    data, _, _ = synthetic
    data["touches"] = []
    state = state_for_tip(np.array([0.4, 0.1, 0.2]), [0.3, 0.2, -0.1], data["tip"])
    calls = []

    def read(self):
        calls.append(1)
        return copy.deepcopy(state)

    monkeypatch.setattr(module.Collector, "read_state", read)
    monkeypatch.setattr(module.time, "sleep", lambda _: None)
    sample = module.capture_touch(data, (0, 0), "fit", tmp_path)
    assert len(calls) == 2
    assert np.allclose(sample["point_base_m"], [0.4, 0.1, 0.2])
    assert not list(tmp_path.iterdir())
    state["F_T_EE"][14] += 0.01
    with pytest.raises(ValueError, match="F_T_EE"):
        module.capture_touch(data, (1, 1), "fit", tmp_path)


@pytest.fixture
def board_camera(module, monkeypatch):
    cv2 = module.cv2
    board = np.zeros((440, 320), np.uint8)
    for y in range(11):
        for x in range(8):
            if (x + y) % 2 == 0:
                board[y * 40 : (y + 1) * 40, x * 40 : (x + 1) * 40] = 255
    image = cv2.copyMakeBorder(board, 80, 80, 80, 80, cv2.BORDER_CONSTANT, value=160)
    ok, png = cv2.imencode(".png", image)
    assert ok
    camera = {
        "serial": "335222074065",
        "width": 480,
        "height": 600,
        "K": [[800.0, 0, 240.0], [0, 800.0, 300.0], [0, 0, 1]],
        "distortion": [0.0] * 5,
        "distortion_model": "distortion.brown_conrady",
        "png_b64": base64.b64encode(png).decode(),
    }

    def response(*a, **kw):
        return io.BytesIO(
            json.dumps({**camera, "host_received_s": module.time.time()}).encode()
        )

    monkeypatch.setattr(module.urllib.request, "urlopen", response)
    return camera


def test_init_numbered_board_recheck_and_resume(
    module, board_camera, tmp_path, monkeypatch
):
    root = tmp_path / "session"
    config = module.CaptureConfig(
        "single",
        "335222074065",
        "http://offline",
        ("reader",),
        squares_x=8,
        squares_y=11,
        square_m=0.029,
        board_type="checkerboard",
    )

    def no_robot(self):
        raise AssertionError("init/check-board must not read the robot")

    monkeypatch.setattr(module.Collector, "read_state", no_robot)
    data = module.init_session(root, config, module.DEFAULT_TIP, "192.0.2.1")
    assert len(data["reference"]["points_px"]) == 70
    assert (root / "board_numbered.png").is_file()
    assert data["reference"]["reprojection_px"]["rms"] < 1
    check = module.check_board(data, root)
    assert check["corner_drift_px"]["max"] < 0.01
    with module.locked_session(root) as saved:
        assert saved["tip"] == data["tip"]
        assert saved["touches"] == []
    with pytest.raises(ValueError, match="already exists"):
        module.init_session(root, config, module.DEFAULT_TIP, "192.0.2.1")
    board_camera["serial"] = "wrong-camera"
    with pytest.raises(ValueError, match="serial"):
        module.check_board(data, root)


def test_recheck_rejects_board_movement(module, synthetic, tmp_path, monkeypatch):
    data, _, _ = synthetic
    data["reference"]["camera"]["serial"] = "test-camera"
    data["reference"]["points_px"] = [[10.0, 10.0], [20.0, 20.0]]
    moved = copy.deepcopy(data["reference"])
    moved["points_px"] = [[13.0, 10.0], [23.0, 20.0]]
    monkeypatch.setattr(module, "board_snapshot", lambda *_: (moved, b"", b""))
    with pytest.raises(ValueError, match="moved"):
        module.check_board(data, tmp_path)
    assert not list(tmp_path.iterdir())


def test_guided_resume_exclude_and_recheck_invalidation(
    module, synthetic, tmp_path, monkeypatch
):
    """Each accepted touch survives an interrupted guide; retry archives old points."""
    import sys

    data, _, _ = synthetic
    root = tmp_path / "session"
    root.mkdir()
    samples = copy.deepcopy(data["touches"])
    data["touches"] = []
    data["generation"] = 0
    data["board_check"] = None
    module.atomic_json(root / "session.json", data)
    captured = []

    def capture(current, corner, role, folder):
        captured.append((corner, role))
        sample = copy.deepcopy(next(s for s in samples if s["corner"] == list(corner)))
        sample["index"] = len(current["touches"]) + 1
        return sample

    monkeypatch.setattr(module, "capture_touch", capture)

    def run(command, *extra):
        monkeypatch.setattr(
            sys,
            "argv",
            [
                "fixed_board_touch",
                command,
                "--session",
                str(root),
                *extra,
                *(["--gripper-mode", "manual"] if command == "guided" else []),
            ],
        )
        module.main()

    answers = iter(["", "q"])
    monkeypatch.setattr("builtins.input", lambda _: next(answers))
    run("guided")
    assert len(json.loads((root / "session.json").read_text())["touches"]) == 1
    monkeypatch.setattr("builtins.input", lambda _: "")
    run("guided")
    assert len(captured) == 18
    run("guided")
    assert len(captured) == 18
    run("exclude", "--index", "1")
    run("guided")
    saved = json.loads((root / "session.json").read_text())
    assert (
        len(saved["touches"]) == len(module.FIT_CORNERS + module.VALIDATION_CORNERS) + 1
    )
    assert saved["touches"][0]["excluded"]
    assert saved["board_check"] is None
    saved["board_check"] = {"generation": saved["generation"]}
    module.atomic_json(root / "session.json", saved)

    def moved(*args):
        raise ValueError("Camera/board moved")

    monkeypatch.setattr(module, "check_board", moved)
    with pytest.raises(SystemExit) as error:
        run("check-board")
    assert error.value.code == 2
    assert json.loads((root / "session.json").read_text())["board_check"] is None


def test_automatic_capture_checks_hold_before_and_after_reading(
    module, synthetic, tmp_path, monkeypatch
):
    """Automatic capture cannot save a touch after the gripper has lost position."""
    import sys

    data, _, _ = synthetic
    sample = copy.deepcopy(data["touches"][0])
    data["touches"] = []
    root = tmp_path / "session"
    root.mkdir()
    module.atomic_json(root / "session.json", data)
    events = []

    class Guard:
        settings = {"position": 227}

        def __init__(self, *args):
            self.checks = 0

        def __enter__(self):
            events.append("close_verified")
            return self

        def prompt(self, text):
            events.append("prompt")
            return ""

        def check(self):
            self.checks += 1
            if self.checks == 3:
                raise ValueError("Gripper hold failed during arm state read")
            return {"position": 227}

        def __exit__(self, *args):
            events.append("stop")

    monkeypatch.setattr(module, "GripperHold", Guard)
    monkeypatch.setattr(module, "load_settings", lambda _: {})

    def capture(*args):
        events.append("read_robot")
        return sample

    monkeypatch.setattr(module, "capture_touch", capture)
    monkeypatch.setattr(sys, "argv", ["touch", "guided", "--session", str(root)])
    with pytest.raises(SystemExit) as error:
        module.main()
    assert error.value.code == 2
    assert events == ["close_verified", "prompt", "read_robot", "stop"]
    assert json.loads((root / "session.json").read_text())["touches"] == []


def test_measured_pitch_refits_image_geometry(module, synthetic):
    """Independent ruler spans affect both board points and camera PnP scale."""
    data, _, _ = synthetic
    config = module.CaptureConfig(**data["config"])
    board = {**data["board"], "pitch_xy_m": [0.177 / 6, 0.265 / 9]}
    assert np.allclose(module.corner_point((6, 9), config, board), [0.177, 0.265, 0])
    obj = np.array(
        [
            module.corner_point((x, y), config, board)
            for y in range(10)
            for x in range(7)
        ]
    )
    rv = np.array([0.1, 0.2, -0.05])
    tv = np.array([-0.08, -0.1, 0.65])
    camera = data["reference"]["camera"]
    camera["serial"] = "test-camera"
    pixels = module.cv2.projectPoints(
        obj, rv, tv, np.array(camera["K"], dtype=float), np.zeros(5)
    )[0].reshape(-1, 2)
    snapshot = {**data["reference"], "points_px": pixels.tolist()}
    result = module.refit_snapshot(snapshot, config, board)
    assert np.allclose(result["T_camera_board"], pose(rv, tv), atol=1e-7)
    assert result["points_px"] == snapshot["points_px"]
    assert result["reprojection_px"]["rms"] < 1e-6
    assert "pitch_xy_m" not in data["board"]


@pytest.mark.parametrize(
    "pitch", [[0, 0.03], [-0.03, 0.03], [float("nan"), 0.03], [0.03]]
)
def test_invalid_measured_pitch_rejected(module, synthetic, pitch):
    data, _, _ = synthetic
    with pytest.raises(ValueError, match="pitch"):
        module.corner_point(
            (0, 0), module.CaptureConfig(**data["config"]), {"pitch_xy_m": pitch}
        )


@pytest.mark.parametrize(
    "role,rms,maximum,passed",
    [
        ("fit", 3.0, 6.0, True),
        ("fit", 3.001, 6.0, False),
        ("validation", 5.0, 6.0, True),
        ("validation", 5.001, 6.0, False),
        ("fit", 1.5, 6.001, False),
        ("validation", 1.5, 6.001, False),
    ],
)
def test_role_specific_rms_and_six_mm_max_gate(module, role, rms, maximum, passed):
    """Fit and validation use distinct RMS gates; both retain max <= 6 mm."""
    residuals = {
        "fit": {"rms": 1, "max": 1},
        "validation": {"rms": 1, "max": 1},
    }
    residuals[role] = {"rms": rms, "max": maximum}
    assert module.touch_quality_passed(residuals) is passed
