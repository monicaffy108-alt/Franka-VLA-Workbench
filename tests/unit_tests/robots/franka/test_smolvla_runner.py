# Copyright 2026 The RPent Authors. Apache-2.0.
"""Cover the SmolVLA action convention and observation/execute loop offline."""

import json
from contextlib import contextmanager
from io import StringIO

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from robots.franka.run_smolvla import (
    make_policy_observation,
    run_policy,
)
from robots.franka.smolvla_actions import decode_libero_action


def test_libero_action_maps_relative_translation_rotation_and_gripper() -> None:
    """Use the OSC controller's units and the simulator gripper's sign."""
    xyz, rotvec, gripper = decode_libero_action([0.2, -2, 0, 0.6, -0.2, 0, -0.7])
    np.testing.assert_allclose(xyz, [0.01, -0.05, 0])
    np.testing.assert_allclose(rotvec, [0.3, -0.1, 0])
    assert gripper is True
    assert decode_libero_action([0] * 6 + [0.7])[2] is False
    assert decode_libero_action([0] * 7)[2] is None
    with pytest.raises(ValueError, match="finite LIBERO action"):
        decode_libero_action([0] * 6 + [np.nan])


def test_single_camera_only_encodes_tcp_rotvec_and_finger_positions() -> None:
    """A single wrist image is sufficient and the gripper aperture becomes two values."""
    result = make_policy_observation(
        {
            "wrist_images": np.full((8, 16, 3), 31, dtype=np.uint8),
            "tcp_pose": [0.4, -0.1, 0.2, *Rotation.from_rotvec([0.3, 0, 0]).as_quat()],
            "gripper_width_m": 0.06,
        },
        "Pick up the pink cube.",
    )
    assert set(result) == {"observation.images.image2", "observation.state", "task"}
    image = result["observation.images.image2"]
    assert image.shape == (256, 256, 3)
    assert image.dtype == np.uint8
    assert (image[128, 128] == 31).all()
    np.testing.assert_allclose(
        result["observation.state"], [0.4, -0.1, 0.2, 0.3, 0, 0, 0.03, -0.03]
    )


def test_reobserves_after_executing_each_prediction_prefix() -> None:
    """A second model call sees the state after the first executed chunk."""
    events = []

    class Env:
        x = 0.4

        @contextmanager
        def motion_session(self, *, policy):
            assert policy is True
            events.append("acquired")
            yield
            events.append("released")

        def get_wrist_observation(self):
            return {
                "wrist_images": np.zeros((8, 16, 3), dtype=np.uint8),
                "tcp_pose": [self.x, 0, 0.2, 0, 0, 0, 1],
                "gripper_width_m": 0.085,
            }

        def smolvla_chunk_step(self, actions):
            self.x += float(actions[:, 0].sum()) * 0.05
            events.append((len(actions), actions[:, 6].tolist()))
            return {"actions_executed": len(actions), "observed_pose": [self.x]}

    class Model:
        def predict(self, obs):
            events.append(round(float(obs["observation.state"][0]), 3))
            return np.array([[0.2, 0, 0, 0, 0, 0, -1], [0.4, 0, 0, 0, 0, 0, 1]])

    trace = StringIO()
    assert (
        run_policy(Env(), Model(), "task", chunks=2, steps_per_chunk=2, trace=trace)
        == 4
    )
    assert events == [
        "acquired",
        0.4,
        (2, [-1, 1]),
        0.43,
        (2, [-1, 1]),
        "released",
    ]
    records = [json.loads(line) for line in trace.getvalue().splitlines()]
    assert [r["chunk"] for r in records] == [0, 1]
    np.testing.assert_allclose([r["observed_pose"][0] for r in records], [0.43, 0.46])
