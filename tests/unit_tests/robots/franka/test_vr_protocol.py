# Copyright 2026 The RPent Authors. Apache-2.0.
"""Offline Open-Teach Quest protocol and retargeting checks."""

from __future__ import annotations

import numpy as np
import pytest

from robots.franka.vr_protocol import (
    QuestPoseMapper,
    hand_frame,
    normalize_open_teach_switch,
    parse_hand_message,
)


def _points() -> np.ndarray:
    points = np.zeros((24, 3), dtype=float)
    points[6] = [0.04, 0.08, 0.0]
    points[16] = [-0.04, 0.08, 0.0]
    points[19] = [0.0, 0.05, 0.0]
    points[20] = [0.06, 0.05, 0.0]
    return points


def _wire(points: np.ndarray, marker: str = "absolute") -> bytes:
    vectors = "|".join(",".join(str(value) for value in point) for point in points)
    return f"{marker}:{vectors}:".encode()


def test_open_teach_wire_message_decodes_exact_keypoints():
    points = _points()
    marker, decoded = parse_hand_message(_wire(points))
    assert marker == "absolute"
    np.testing.assert_allclose(decoded, points)


@pytest.mark.parametrize(
    ("value", "expected"),
    [("Low", "Low"), ("High", "High"), ("None", "High"), ("Invalid", "High")],
)
def test_open_teach_switch_matches_detector_fallback(value, expected):
    assert normalize_open_teach_switch(value) == expected


@pytest.mark.parametrize(
    "message",
    [b"unknown:0,0,0", b"absolute:0,0", b"absolute:not-a-number,0,0"],
)
def test_open_teach_wire_message_rejects_malformed_input(message):
    with pytest.raises(ValueError):
        parse_hand_message(message)


def test_hand_frame_is_a_rigid_transform():
    frame = hand_frame(_points())
    np.testing.assert_allclose(frame[:3, :3].T @ frame[:3, :3], np.eye(3), atol=1e-6)
    assert np.linalg.det(frame[:3, :3]) == pytest.approx(1.0)
    np.testing.assert_allclose(frame[3], [0, 0, 0, 1])


def test_mapper_uses_relative_motion_and_continuous_pinch_width():
    mapper = QuestPoseMapper({}, gripper_max_width=0.085)
    initial = _points()
    robot = np.eye(4)
    robot[:3, 3] = [0.45, 0.0, 0.2]
    mapper.reset(robot, initial, 0.085)
    moved = initial.copy()
    moved += [0.01, 0.0, 0.0]
    moved[20] = moved[19] + [0.025, 0.0, 0.0]

    target, width, metrics = mapper.target(moved, resolution="High")

    assert not np.allclose(target[:3, 3], robot[:3, 3])
    assert 0 <= width < 0.085
    assert metrics["pinch_distance_m"] == pytest.approx(0.025)


def test_mapper_rejects_motion_outside_start_relative_envelope():
    mapper = QuestPoseMapper(
        {"max_displacement_m": [0.02, 0.02, 0.02]}, gripper_max_width=0.085
    )
    initial = _points()
    mapper.reset(np.eye(4), initial, 0.085)
    moved = initial + [0.2, 0.0, 0.0]
    with pytest.raises(ValueError, match="workspace"):
        mapper.target(moved, resolution="High")
