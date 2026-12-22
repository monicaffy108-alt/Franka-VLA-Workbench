# Copyright 2026 The RPent Authors.

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))

from calibrate_gello_offsets import (  # noqa: E402
    ROBO_LAB_JOINT_SIGNS,
    SINGLE_ARM_CALIBRATION_POSE,
    determine_offsets,
)
from dual_franka_gello.gello import (  # noqa: E402
    PANDA_JOINT_LOWER,
    GelloConfig,
    GelloMapper,
    PandaJointPositionNormalizer,
    dynamixel_position_to_radians,
)

LEADER_HOME = np.array([0.0, -np.pi / 5, 0.0, -4 * np.pi / 5, 0.0, 3 * np.pi / 5, 0.0])


def config(*, robot_j7: float = np.pi / 4) -> GelloConfig:
    value = GelloConfig(
        port="/dev/null",
        joint_ids=(1, 2, 3, 4, 5, 6, 7),
        joint_offsets=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        joint_signs=(1, 1, 1, 1, 1, 1, 1),
        gripper_config=(8, 0.0, 90.0),
        gello_reference_joints_rad=tuple(LEADER_HOME),
        robot_reference_joints_rad=tuple(np.r_[LEADER_HOME[:6], robot_j7]),
    )
    value.validate()
    return value


def test_gello_zero_compensates_franka_hand_mounting_rotation() -> None:
    mapper = GelloMapper(config())
    result = mapper.map(np.r_[LEADER_HOME, np.pi / 4])
    expected = np.r_[LEADER_HOME[:6], np.pi / 4]
    np.testing.assert_allclose(result[:7], expected)
    assert result[7] == pytest.approx(0.5)


@pytest.mark.parametrize(
    ("raw_count", "expected"),
    [
        (2048, np.pi),
        (0xFFFFFFE4, -28 / 2048 * np.pi),
    ],
)
def test_dynamixel_extended_position_uses_signed_counts(
    raw_count: int, expected: float
) -> None:
    assert dynamixel_position_to_radians(raw_count) == pytest.approx(expected)


def test_calibration_selects_pi_over_two_assembly_branches() -> None:
    branch = np.array([2, 1, -2, 3, 0, 2, 4])
    offsets = branch * np.pi / 2
    residual = np.deg2rad(np.array([0.2, -0.3, 0.1, 0.4, -0.2, 0.3, -0.1]))
    raw = (SINGLE_ARM_CALIBRATION_POSE + residual) * ROBO_LAB_JOINT_SIGNS + offsets

    calibrated, error = determine_offsets(
        raw, SINGLE_ARM_CALIBRATION_POSE, ROBO_LAB_JOINT_SIGNS
    )

    np.testing.assert_allclose(calibrated, offsets)
    np.testing.assert_allclose(error, residual)


def test_example_config_encodes_franka_hand_neutral_offset() -> None:
    example = json.loads((ROOT / "config" / "teleop.example.json").read_text())
    for side in ("left", "right"):
        configured = GelloConfig.from_mapping(example[side]["gello"])
        assert configured.gello_reference_joints_rad[6] == pytest.approx(0.0)
        assert configured.robot_reference_joints_rad[6] == pytest.approx(np.pi / 4)
        assert configured.j7_offset_rad == pytest.approx(np.pi / 4)


def test_franka_hand_joint_seven_retains_direction_and_scale() -> None:
    mapper = GelloMapper(config())
    first = np.r_[LEADER_HOME, 0.0]
    second = np.r_[LEADER_HOME[:6], LEADER_HOME[6] + 0.01, 0.0]
    assert mapper.map(first)[6] == pytest.approx(np.pi / 4)
    assert mapper.map(second)[6] == pytest.approx(np.pi / 4 + 0.0099)


def test_joint_normalizer_removes_encoder_turns_continuously() -> None:
    normalizer = PandaJointPositionNormalizer()
    first = np.r_[LEADER_HOME[:6], 2 * np.pi]
    second = np.r_[LEADER_HOME[:6], 0.01]
    assert normalizer.normalize(first)[0][6] == pytest.approx(0.0)
    assert normalizer.normalize(second)[0][6] == pytest.approx(0.01)


def test_limit_clipping_preserves_unclipped_target() -> None:
    mapper = GelloMapper(config())
    raw = np.r_[LEADER_HOME, 0.0]
    raw[0] = PANDA_JOINT_LOWER[0] - 0.1
    result = mapper.map(raw)
    assert result[0] == pytest.approx(PANDA_JOINT_LOWER[0])
    assert mapper.last_unclipped_target[0] == pytest.approx(raw[0])
    assert mapper.last_clipped_joints == (1,)


def test_reference_mapping_rejects_non_j7_offsets() -> None:
    leader = LEADER_HOME.copy()
    robot = leader.copy()
    robot[0] += 0.1
    value = GelloConfig(
        port="/dev/null",
        joint_ids=(1, 2, 3, 4, 5, 6, 7),
        joint_offsets=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        joint_signs=(1, 1, 1, 1, 1, 1, 1),
        gripper_config=(8, 0.0, 90.0),
        gello_reference_joints_rad=tuple(leader),
        robot_reference_joints_rad=tuple(robot),
    )
    with pytest.raises(ValueError, match="identical J1-J6"):
        value.validate()
