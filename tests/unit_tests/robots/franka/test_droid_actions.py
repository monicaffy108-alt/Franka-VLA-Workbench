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
            "max_tracking_error": [0.05] * 7,
            "joint_delta_scale": [999] * 7,
        },
        control_hz=100.0,
    )


@pytest.mark.parametrize("value", [-2, -1, -0.5, 0, 0.5, 1, 2])
def test_velocity_scaling_preserves_amplitude_and_sign(value):
    a = adapter()
    target, _ = a.targets([value] * 7 + [0], np.zeros(7))
    np.testing.assert_allclose(target, np.full(7, np.clip(value * 0.2, -0.05, 0.05)))


@pytest.mark.parametrize("value", [-1, 1])
def test_joint_limits_reject_unsafe_bounded_targets(value):
    with pytest.raises(ValueError, match="joint limits"):
        adapter().targets([value] * 7 + [0], [0.999 * value] * 7)


@pytest.mark.parametrize("position", [-1, 0, 0.4999, 0.5, 0.5001, 1, 2])
def test_gripper_matches_droid_binary_threshold(position):
    _, width = adapter().targets([0] * 7 + [position], [0] * 7)
    assert width == pytest.approx((0.0 if position > 0.5 else 0.085))


@pytest.mark.parametrize(
    "settings",
    [
        {"frequency_hz": 30},
        {"execution_horizon": 16},
        {"execution_horizon": True},
        {"contract_id": "joint_delta"},
    ],
)
def test_incompatible_execution_contract_rejected(settings):
    with pytest.raises(ValueError):
        adapter(**settings)


@pytest.mark.parametrize("command_hz", [15, 50, 100])
def test_robolab_command_frequency_is_independent_of_policy_rate(command_hz):
    a = DroidActionAdapter(
        {},
        {
            "max_velocity": [0.3] * 7,
            "joint_lower": [-2] * 7,
            "joint_upper": [2] * 7,
            "gripper_max_width": 0.085,
            "max_tracking_error": [0.05] * 7,
        },
        control_hz=command_hz,
    )
    assert a.frequency_hz == 15
    assert a.command_hz == command_hz
    np.testing.assert_allclose(a.delta_limit, [0.2] * 7)


@pytest.mark.parametrize("command_hz", [0, 14.9, 100.1, float("nan")])
def test_robolab_command_frequency_is_bounded(command_hz):
    with pytest.raises(ValueError, match="command frequency"):
        DroidActionAdapter(
            {},
            {
                "max_velocity": [0.3] * 7,
                "joint_lower": [-2] * 7,
                "joint_upper": [2] * 7,
                "gripper_max_width": 0.085,
                "max_tracking_error": [0.05] * 7,
            },
            control_hz=command_hz,
        )


@pytest.mark.parametrize("local_velocity", [0.03, 0.3, 0.4, 4.0])
def test_droid_action_scale_is_independent_of_controller_speed(local_velocity):
    bridge = {
        "max_velocity": [local_velocity] * 7,
        "joint_lower": [-2] * 7,
        "joint_upper": [2] * 7,
        "gripper_max_width": 0.085,
        "max_tracking_error": [0.05] * 7,
    }
    a = DroidActionAdapter({}, bridge, control_hz=100)
    np.testing.assert_allclose(a.delta_limit, [0.2] * 7)
    target, _ = a.targets([0.1] * 7 + [0], np.zeros(7))
    np.testing.assert_allclose(target, [0.02] * 7)
    assert a.metadata()["controller_velocity_limit_rad_s"] == [local_velocity] * 7


@pytest.mark.parametrize("horizon", [1, 8, 15])
def test_execution_horizon_supports_full_prediction(horizon):
    assert adapter(execution_horizon=horizon).execution_horizon == horizon
    assert adapter().execution_horizon == 8
    assert adapter().frequency_hz == 15.0


@pytest.mark.parametrize("lead", [0, -0.01, 0.051, True, float("nan")])
def test_reference_lead_rejects_invalid_values(lead):
    with pytest.raises(ValueError, match="reference_lead"):
        adapter(reference_lead_rad=lead)


def test_each_action_anchors_to_measurement_without_accumulating():
    a = adapter()
    q = np.zeros(7)
    for _ in range(50):
        target, _ = a.targets([0.1] * 7 + [1], q)
        np.testing.assert_allclose(target, 0.02)
    moved, _ = a.targets([0.1] * 7 + [1], [0.005] * 7)
    np.testing.assert_allclose(moved, 0.025)
    reverse, width = a.targets([-0.1] * 7 + [1], [0.005] * 7)
    np.testing.assert_allclose(reverse, -0.015)
    assert width == 0
    zero, _ = a.targets([0] * 8, [0.005] * 7)
    np.testing.assert_allclose(zero, 0.005)


def test_measured_anchor_reproduces_saved_j4_target_without_old_residual():
    a = adapter()
    a.lower[3] = -3.0718
    a.upper[3] = -0.0698
    q = np.zeros(7)
    q[3] = -3.0498046260992226
    action = np.zeros(8)
    action[3] = -0.028487760573625565
    target, _ = a.targets(action, q)
    assert target[3] == pytest.approx(-3.0555021782139478)
    # A genuinely out-of-bounds target remains rejected by the same limit.
    q[3] = -3.07
    with pytest.raises(ValueError, match="joint limits"):
        a.targets(action, q)


def test_previous_persistent_contract_is_not_silently_accepted():
    with pytest.raises(ValueError, match="Unsupported DROID action contract"):
        adapter(contract_id="droid_bounded_reference_binary_gripper_v3")


def test_tracking_limit_is_tighter_than_configured_lead():
    a = adapter()
    a.lead_limits[:] = 0.02
    target, _ = a.targets([1] * 8, np.zeros(7))
    np.testing.assert_allclose(target, 0.02)
