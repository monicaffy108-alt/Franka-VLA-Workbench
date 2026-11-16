# Copyright 2026 The RPent Authors. Apache-2.0.
"""Observable DROID normalized velocity, measured target and width semantics."""

import numpy as np
import pytest

from robots.franka.droid_actions import DroidActionAdapter


def adapter(**settings):
    return DroidActionAdapter(
        settings,
        {
            "max_velocity": [0.3] * 4 + [0.4] * 3,
            "joint_lower": [-1] * 7,
            "joint_upper": [1] * 7,
            "gripper_max_width": 0.085,
            "joint_delta_scale": [999] * 7,
        },
        control_hz=15.0,
    )


@pytest.mark.parametrize("value", [-2, -1, -0.5, 0, 0.5, 1, 2])
def test_velocity_scaling_preserves_amplitude_and_sign(value):
    a = adapter()
    target, _ = a.targets([value] * 7 + [0], np.zeros(7))
    np.testing.assert_allclose(
        target, np.clip(value, -1, 1) * np.array([0.3] * 4 + [0.4] * 3) / 15
    )


@pytest.mark.parametrize("value", [-1, 1])
def test_joint_limits_clip_measured_relative_targets(value):
    target, _ = adapter().targets([value] * 7 + [0], [0.999 * value] * 7)
    np.testing.assert_allclose(target, [value] * 7)


@pytest.mark.parametrize("position", [-1, 0, 0.4999, 0.5, 0.5001, 1, 2])
def test_gripper_is_continuous_position_without_halfway_threshold(position):
    _, width = adapter().targets([0] * 7 + [position], [0] * 7)
    assert width == pytest.approx((1 - np.clip(position, 0, 1)) * 0.085)


@pytest.mark.parametrize(
    "settings",
    [
        {"frequency_hz": 30},
        {"execution_horizon": 15},
        {"execution_horizon": True},
        {"contract_id": "joint_delta"},
    ],
)
def test_incompatible_execution_contract_rejected(settings):
    with pytest.raises(ValueError):
        adapter(**settings)


def test_droid_reference_velocity_caps_faster_local_hardware():
    bridge = {
        "max_velocity": [4] * 7,
        "joint_lower": [-2] * 7,
        "joint_upper": [2] * 7,
        "gripper_max_width": 0.085,
    }
    a = DroidActionAdapter({}, bridge, control_hz=15)
    np.testing.assert_allclose(a.delta_limit, [0.2] * 7)
