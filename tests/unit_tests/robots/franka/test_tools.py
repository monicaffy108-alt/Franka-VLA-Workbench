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

"""Offline Franka primitive and state-capture tests."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from robots.franka.perception import back_project, load_calibration_bundle
from robots.franka.site_config import (
    set_robot_config_path,
    validate_calibration_sources,
)
from robots.franka.tools import (
    FrankaPrimitives,
    coerce_vec3,
    dump_state,
    view_camera_meta,
    view_env_state,
)
from rpent.session import EnvState
from rpent.tools import iter_tools


class FakeEnv:
    def __init__(self) -> None:
        self.moves: list[np.ndarray] = []
        self.rotations: list[np.ndarray] = []
        self.gripper_open = True
        self.chunks: list[np.ndarray] = []
        self.observation_calls = 0

    def reset(self):
        return {"ok": True}

    def move_delta(self, value):
        self.moves.append(np.asarray(value))
        return {"ok": True}

    def rotate_delta(self, value):
        self.rotations.append(np.asarray(value))
        return {"ok": True}

    def set_gripper(self, *, open: bool):
        self.gripper_open = open
        return {"ok": True, "open": open}

    def _obs(self):
        return {
            "main_images": np.zeros((8, 8, 3), dtype=np.uint8),
            "extra_view_images": np.ones((1, 8, 8, 3), dtype=np.uint8),
            "main_depths": np.ones((8, 8), dtype=np.float32),
            "wrist_depths": np.ones((8, 8), dtype=np.float32) * 0.5,
            "extra_view_depths": np.ones((1, 8, 8), dtype=np.float32) * 2,
            "states": np.zeros(8, dtype=np.float32),
        }

    def get_observation(self):
        self.observation_calls += 1
        return self._obs()

    def get_robot_state(self):
        return {"tcp_pose": [0.5, 0.0, 0.2, 0.0, 0.0, 0.0, 1.0]}

    def get_camera_meta(self):
        return {"depth_unit": "m", "cameras": {"wrist_1": {"fx": 100.0}}}

    def chunk_step(self, actions):
        self.chunks.append(np.asarray(actions))
        return {"terminated": False, "truncated": False, "observation": self._obs()}


class FakeModel:
    def predict(self, observation, options=None):
        assert observation["task_descriptions"] == "pick up the cube"
        assert options == {"mode": "eval"}
        return np.zeros((2, 7), dtype=np.float32)


def test_back_project_schema_and_description_require_pixel_coordinates():
    from robots.franka import perception

    definition = next(
        item for item in iter_tools(perception) if item.name == "back_project"
    )
    assert definition.input_schema["required"] == ["row", "col"]
    assert "required integer image coordinates" in definition.description


def _primitives(env: FakeEnv, *, model=None, check_cancelled=lambda: None):
    return FrankaPrimitives(
        env=env,
        model=model,
        task_description="default task",
        check_cancelled=check_cancelled,
    )


def test_vec3_validation_and_motion_forwarding():
    env = FakeEnv()
    primitives = _primitives(env)

    primitives.move_delta([0.01, 0.0, -0.02])
    primitives.rotate_delta([0.0, 0.0, 0.1])

    np.testing.assert_allclose(env.moves[0], [0.01, 0.0, -0.02])
    np.testing.assert_allclose(env.rotations[0], [0.0, 0.0, 0.1])
    with pytest.raises(ValueError, match="exactly 3"):
        coerce_vec3([1.0, 2.0], name="delta")


def test_gripper_error_preserves_environment_payload(monkeypatch):
    env = FakeEnv()
    payload = {"ok": False, "error": "gripper blocked"}
    monkeypatch.setattr(env, "set_gripper", lambda **kwargs: payload)

    result = _primitives(env).close_gripper()

    assert result.is_error
    assert result.to_dict() == {"ok": False, "error": "gripper blocked"}
    assert payload == {"ok": False, "error": "gripper blocked"}


def test_dump_state_saves_canonical_rgbd_artifacts(tmp_path: Path):
    env = FakeEnv()
    primitives = _primitives(env)
    state = EnvState(tmp_path)

    record = dump_state(
        primitives,
        state,
        command={"action": "move_delta"},
        result={"ok": True},
        elapsed_s=0.2,
    )

    assert record.artifacts == {
        "camera.png",
        "camera_depth.npy",
        "camera_meta.json",
        "wrist.png",
        "wrist_depth.npy",
    }
    output_native = view_env_state(state=state)
    assert output_native.images == [
        state.load_bytes("camera.png"),
        state.load_bytes("wrist.png"),
    ]
    assert view_camera_meta(state=state).data["camera_meta"]["depth_unit"] == "m"


@pytest.mark.parametrize("max_chunks, expected", [(None, 8), (3, 3), (20, 20)])
def test_vla_grasp_runs_bounded_chunks(max_chunks, expected):
    env = FakeEnv()
    primitives = _primitives(env, model=FakeModel())

    kwargs = {} if max_chunks is None else {"max_chunks": max_chunks}
    result_native = primitives.vla_grasp("pick up the cube", **kwargs)
    result = result_native.data

    assert result["chunks_executed"] == expected
    assert len(env.chunks) == expected
    # Obs is fetched once, then threaded from each chunk_step result.
    assert env.observation_calls == 1


def test_vla_grasp_keeps_observations_out_of_planner_result(monkeypatch, tmp_path):
    env = FakeEnv()
    chunk_observation = env._obs()
    chunk_observation["main_images"] = np.ones((224, 224, 3), dtype=np.uint8)
    chunk_result = {
        "ok": True,
        "actions_executed": 15,
        "observation": chunk_observation,
        "terminated": False,
        "truncated": False,
    }
    monkeypatch.setattr(env, "chunk_step", lambda actions: chunk_result)
    observations = []

    class RecordingModel:
        def predict(self, observation, options=None):
            observations.append(observation)
            return np.zeros((15, 8), dtype=np.float32)

    primitives = _primitives(env, model=RecordingModel())
    result = primitives.vla_grasp("pick up the cube", max_chunks=2)

    assert observations[1]["main_images"] is chunk_observation["main_images"]
    assert "task_descriptions" not in chunk_observation
    assert chunk_result["observation"] is chunk_observation
    assert env.observation_calls == 1
    assert result.data["chunks_executed"] == 2
    assert result.data["last_chunk"] == {
        "ok": True,
        "actions_executed": 15,
        "terminated": False,
        "truncated": False,
    }
    assert "[truncated]" not in result.to_text()
    state = EnvState(tmp_path)
    dump_state(
        primitives,
        state,
        command={"action": "vla_grasp"},
        result=result.to_dict(),
        elapsed_s=0.1,
    )
    snapshot = view_env_state(state=state)
    assert snapshot.data["result"]["last_chunk"] == result.data["last_chunk"]
    assert len(snapshot.images) == 2
    assert "[truncated]" not in snapshot.to_text()


def test_back_project_reads_rpent_state_artifacts(tmp_path: Path):
    state = EnvState(tmp_path)
    with state.record_step(
        state={"raw_base_state": {"tcp_pose": [0, 0, 0, 0, 0, 0, 1]}}
    ) as step:
        state.save("wrist_depth.npy", np.full((4, 4), 0.5), step=step)
        state.save(
            "camera_meta.json",
            {
                "observation_camera_map": {"main": "wrist_cam"},
                "cameras": {
                    "wrist_cam": {"intrinsic_K": [[100, 0, 2], [0, 100, 2], [0, 0, 1]]}
                },
            },
            step=step,
        )

    config = tmp_path / "robot_config.yaml"
    fixtures = Path(__file__).parent / "fixtures"
    config.write_text(
        "perception:\n"
        "  calibration:\n"
        f"    external: {fixtures / 'fr3_external_apriltag_eye_on_base.yaml'}\n"
        f"    wrist: {fixtures / 'fr3_wrist_apriltag_ee_eye_on_hand.yaml'}\n"
    )
    set_robot_config_path(config)
    try:
        result_native = back_project(row=2, col=2, camera="wrist", state=state)
        result = result_native.data
    finally:
        set_robot_config_path(None)

    assert result["coordinate_frame"] == "franka_base"
    assert result["depth_m"] == 0.5
    assert len(result["point_base"]) == 3


def test_back_project_applies_intrinsics_flip_y(tmp_path: Path):
    state = EnvState(tmp_path)
    with state.record_step(
        state={"raw_base_state": {"tcp_pose": [0, 0, 0, 0, 0, 0, 1]}}
    ) as step:
        state.save("camera_depth.npy", np.ones((4, 4)), step=step)
        state.save(
            "camera_meta.json",
            {
                "observation_camera_map": {"main": "external_cam"},
                "cameras": {
                    "external_cam": {
                        "intrinsic_K": [
                            [100, 0, 2],
                            [0, 100, 2],
                            [0, 0, 1],
                        ],
                        "intrinsics_pixel_transform": "flip_y",
                        "output_resolution": [4, 4],
                    }
                },
            },
            step=step,
        )

    config = tmp_path / "robot_config.yaml"
    fixtures = Path(__file__).parent / "fixtures"
    config.write_text(
        "perception:\n"
        "  calibration:\n"
        f"    external: {fixtures / 'fr3_external_apriltag_eye_on_base.yaml'}\n"
    )
    set_robot_config_path(config)
    try:
        result = back_project(
            row=0, col=2, camera="third_person", debug=True, state=state
        ).data
    finally:
        set_robot_config_path(None)

    # Display row 0 maps to factory-intrinsic row 3. With cy=2 and fy=100,
    # the camera-frame Y coordinate is +0.01 m at a depth of 1 m.
    assert np.isclose(result["debug"]["point_camera"][1], 0.01)


def test_back_project_applies_inverse_brown_conrady(tmp_path: Path):
    rs = pytest.importorskip("pyrealsense2")
    state = EnvState(tmp_path)
    k_matrix = [[2, 0, 1.5], [0, 2, 1.5], [0, 0, 1]]
    coeffs = [-0.05, 0.04, 0.001, -0.002, -0.01]
    with state.record_step(
        state={"raw_base_state": {"tcp_pose": [0, 0, 0, 0, 0, 0, 1]}}
    ) as step:
        state.save("wrist_depth.npy", np.full((4, 4), 0.5), step=step)
        state.save(
            "camera_meta.json",
            {
                "observation_camera_map": {"wrist": "wrist_cam"},
                "cameras": {
                    "wrist_cam": {
                        "intrinsic_K": k_matrix,
                        "raw_color_intrinsics": {
                            "width": 4,
                            "height": 4,
                            "distortion_model": "distortion.inverse_brown_conrady",
                            "coeffs": coeffs,
                        },
                    }
                },
            },
            step=step,
        )

    config = tmp_path / "robot_config.yaml"
    fixtures = Path(__file__).parent / "fixtures"
    config.write_text(
        "perception:\n"
        "  calibration:\n"
        f"    wrist: {fixtures / 'fr3_wrist_apriltag_ee_eye_on_hand.yaml'}\n"
    )
    set_robot_config_path(config)
    try:
        result = back_project(
            row=0, col=0, camera="wrist", debug=True, state=state
        ).data
    finally:
        set_robot_config_path(None)

    intrinsics = rs.intrinsics()
    intrinsics.width, intrinsics.height = 4, 4
    intrinsics.fx, intrinsics.fy = 2, 2
    intrinsics.ppx, intrinsics.ppy = 1.5, 1.5
    intrinsics.model = rs.distortion.inverse_brown_conrady
    intrinsics.coeffs = coeffs
    expected = rs.rs2_deproject_pixel_to_point(intrinsics, [0, 0], 0.5)
    assert np.allclose(result["debug"]["point_camera"], expected)


def test_load_calibration_bundle_reads_easy_handeye_yamls(tmp_path: Path):
    config = tmp_path / "robot_config.yaml"
    fixtures = Path(__file__).parent / "fixtures"
    config.write_text(
        "perception:\n"
        "  calibration:\n"
        f"    external: {fixtures / 'fr3_external_apriltag_eye_on_base.yaml'}\n"
        f"    wrist: {fixtures / 'fr3_wrist_apriltag_ee_eye_on_hand.yaml'}\n"
    )
    set_robot_config_path(config)
    try:
        bundle = load_calibration_bundle()
    finally:
        set_robot_config_path(None)

    assert bundle["external"]["eye_on_hand"] is False
    assert bundle["external"]["base_frame"] == "fr3_link0"
    assert bundle["wrist"]["eye_on_hand"] is True
    assert bundle["wrist"]["base_frame"] == "fr3_EE"
    # The normalized matrix carries the easy_handeye wrist translation.
    assert bundle["wrist"]["matrix"][:3, 3] == pytest.approx(
        [0.06531670324255999, 0.02759950864247399, -0.1809718238822886]
    )


def test_validate_calibration_sources_accepts_configured_yamls(tmp_path: Path):
    config = tmp_path / "robot_config.yaml"
    fixtures = Path(__file__).parent / "fixtures"
    config.write_text(
        "perception:\n"
        "  calibration:\n"
        f"    external: {fixtures / 'fr3_external_apriltag_eye_on_base.yaml'}\n"
        f"    wrist: {fixtures / 'fr3_wrist_apriltag_ee_eye_on_hand.yaml'}\n"
    )
    set_robot_config_path(config)
    try:
        validate_calibration_sources()
    finally:
        set_robot_config_path(None)


def test_validate_calibration_sources_rejects_missing_yaml(tmp_path: Path):
    config = tmp_path / "robot_config.yaml"
    config.write_text(
        "perception:\n"
        "  calibration:\n"
        "    external: /nonexistent/fr3_external_apriltag_eye_on_base.yaml\n"
    )
    set_robot_config_path(config)
    try:
        with pytest.raises(ValueError, match="easy_handeye"):
            validate_calibration_sources()
    finally:
        set_robot_config_path(None)


def test_view_env_state_labels_image_order_and_native_pixel_bounds(tmp_path):
    state = EnvState(tmp_path)
    with state.record_step(state={}):
        state.save("camera.png", np.zeros((360, 640, 3), dtype=np.uint8))
        state.save("wrist.png", np.full((480, 640, 3), 255, dtype=np.uint8))
    result = view_env_state(state=state)
    images = result.data["attached_images"]
    assert [
        (x["image_index"], x["camera"], x["width"], x["height"]) for x in images
    ] == [(1, "third_person", 640, 360), (2, "wrist", 640, 480)]
    assert images[0]["row_range"] == [0, 359]
    assert images[1]["row_range"] == [0, 479]
    assert all(x["col_range"] == [0, 639] for x in images)
    assert result.images == [
        state.load_bytes("camera.png"),
        state.load_bytes("wrist.png"),
    ]
    assert "row=y increases downward" in result.data["image_coordinate_convention"]
    assert (
        "applies intrinsics_pixel_transform internally"
        in result.data["image_coordinate_convention"]
    )


def test_vla_grasp_rechecks_cancellation_after_prediction():
    env = FakeEnv()
    cancelled = False

    class Model:
        def predict(self, observation, options=None):
            nonlocal cancelled
            cancelled = True
            return np.zeros((15, 8), dtype=np.float32)

    def check():
        if cancelled:
            raise RuntimeError("operator cancelled during inference")

    primitives = _primitives(env, model=Model(), check_cancelled=check)
    with pytest.raises(RuntimeError, match="operator cancelled"):
        primitives.vla_grasp("pick up the cube", max_chunks=1)
    assert env.chunks == []
