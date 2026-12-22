# Copyright 2026 The RPent Authors.
# SPDX-License-Identifier: Apache-2.0
"""Repeatable timed pauses preserve alignment and defer to explicit quit."""

import argparse
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from dual_franka_gello import session_timer
from dual_franka_gello.coordinator import TeleopMode
from dual_franka_gello.operator_controls import handle_control_key
from test_coordinator import build, build_home


@pytest.mark.parametrize("value", ["0", "-1", "nan", "inf", "-inf", "oops"])
def test_invalid_duration_rejected(value):
    parser = argparse.ArgumentParser()
    session_timer.add_stop_after_argument(parser)
    with pytest.raises(SystemExit) as error:
        parser.parse_args([f"--stop-after-s={value}"])
    assert error.value.code == 2


@pytest.mark.parametrize(
    "mode",
    [mode for mode in TeleopMode if mode is not TeleopMode.STOPPED],
)
def test_timer_pauses_both_arms_from_any_mode(monkeypatch, mode):
    now = [100.0]
    monkeypatch.setattr(session_timer.time, "monotonic", lambda: now[0])
    coordinator, left, right, left_leader, right_leader = build()
    try:
        timer = session_timer.SessionTimer(10.0)
        coordinator.mode = TeleopMode.HOLDING
        now[0] = 109.9
        assert not timer.pause_if_expired(coordinator)
        assert not left.stopped and not right.stopped
        # Time spent paused or aligning does not reset the deadline.
        coordinator.mode = mode
        now[0] = 110.0
        assert timer.pause_if_expired(coordinator)
        assert coordinator.mode is TeleopMode.HOLDING
        assert left.holds and right.holds
        assert not left.commands and not right.commands
        assert not left.stopped and not right.stopped
    finally:
        coordinator.close()
    assert left_leader.closed and right_leader.closed


def test_unlimited_default(monkeypatch):
    now = [1.0]
    monkeypatch.setattr(session_timer.time, "monotonic", lambda: now[0])
    timer = session_timer.SessionTimer(None)
    now[0] = 1e10
    assert not timer.pause_if_expired(None)


def test_resume_requires_alignment_and_timer_repeats(monkeypatch):
    now = [100.0]
    monkeypatch.setattr(session_timer.time, "monotonic", lambda: now[0])
    coordinator, left, right, left_leader, right_leader = build()
    try:
        coordinator.connect()
        coordinator.enable()
        assert coordinator.mode is TeleopMode.ACTIVE
        timer = session_timer.SessionTimer(1.0)
        now[0] += 1.0
        assert timer.pause_if_expired(coordinator)
        left_leader.value[0] += 0.6  # Outside the existing 30-degree takeover bound.
        handle_control_key(coordinator, "enter", timer)
        assert coordinator.mode is TeleopMode.ALIGNING
        assert not coordinator.alignment_once()
        assert not left.commands and not right.commands
        left_leader.value[0] = left.q[0]
        assert coordinator.alignment_once()
        assert coordinator.mode is TeleopMode.ACTIVE
        now[0] += 0.9
        assert not timer.pause_if_expired(coordinator)
        assert coordinator.mode is TeleopMode.ACTIVE
        now[0] += 0.1
        assert timer.pause_if_expired(coordinator)
        assert coordinator.mode is TeleopMode.HOLDING
        assert not left.stopped and not right.stopped
    finally:
        coordinator.close()


def test_pausing_incomplete_home_requires_home_before_takeover(monkeypatch):
    now = [100.0]
    monkeypatch.setattr(session_timer.time, "monotonic", lambda: now[0])
    coordinator, left, right = build_home()
    try:
        coordinator.connect()
        coordinator.start_home()
        timer = session_timer.SessionTimer(1.0)
        now[0] += 1.0
        assert timer.pause_if_expired(coordinator)
        assert coordinator.mode is TeleopMode.HOLDING
        assert coordinator.home_paths is None
        assert not coordinator.startup_home_complete
        assert not coordinator.exit_after_home
        with pytest.raises(RuntimeError, match="complete startup home"):
            coordinator.enable()
        assert not left.stopped and not right.stopped
    finally:
        coordinator.close()


def test_deadline_does_not_cancel_explicit_quit(monkeypatch):
    now = [100.0]
    monkeypatch.setattr(session_timer.time, "monotonic", lambda: now[0])
    coordinator, left, right = build_home()
    try:
        coordinator.connect()
        timer = session_timer.SessionTimer(1.0)
        coordinator.request_exit()
        now[0] += 1.0
        assert not timer.pause_if_expired(coordinator)
        assert coordinator.mode is TeleopMode.HOME_PENDING
        assert coordinator.exit_after_home
        for _ in range(150):
            now[0] += 0.01
            assert not timer.pause_if_expired(coordinator)
            if coordinator.home_once():
                break
        assert coordinator.mode is TeleopMode.STOPPED
        assert left.stopped and right.stopped
    finally:
        coordinator.close()


def test_deadline_does_not_restart_stopped_session(monkeypatch):
    now = [100.0]
    monkeypatch.setattr(session_timer.time, "monotonic", lambda: now[0])
    coordinator, left, right, *_ = build()
    try:
        timer = session_timer.SessionTimer(1.0)
        coordinator.stop()
        now[0] += 1.0
        assert not timer.pause_if_expired(coordinator)
        assert coordinator.mode is TeleopMode.STOPPED
        assert left.stopped and right.stopped
        assert not left.holds and not right.holds
    finally:
        coordinator.close()


def test_manual_pause_rearms_full_duration_and_enter_cannot_extend_it(monkeypatch):
    now = [100.0]
    monkeypatch.setattr(session_timer.time, "monotonic", lambda: now[0])
    coordinator, left, right, leader, _ = build()
    try:
        coordinator.connect()
        timer = session_timer.SessionTimer(10.0)
        now[0] = 104.0
        handle_control_key(coordinator, "p", timer)
        now[0] = 200.0
        assert not timer.pause_if_expired(coordinator)
        leader.value[0] += 0.6
        handle_control_key(coordinator, "enter", timer)
        assert coordinator.mode is TeleopMode.ALIGNING
        assert timer.deadline == 210.0
        now[0] = 205.0
        handle_control_key(coordinator, "enter", timer)
        assert timer.deadline == 210.0
        leader.value[0] = left.q[0]
        assert coordinator.alignment_once()
        handle_control_key(coordinator, "enter", timer)
        assert timer.deadline == 210.0
        now[0] = 210.0
        assert timer.pause_if_expired(coordinator)
        for start in (220.0, 240.0):
            now[0] = start
            handle_control_key(coordinator, "enter", timer)
            assert timer.deadline == start + 10.0
            now[0] = start + 10.0
            assert timer.pause_if_expired(coordinator)
            assert not left.stopped and not right.stopped
    finally:
        coordinator.close()


def test_refused_resume_does_not_rearm_timer(monkeypatch):
    now = [100.0]
    monkeypatch.setattr(session_timer.time, "monotonic", lambda: now[0])
    coordinator, left, right = build_home()
    try:
        coordinator.connect()
        timer = session_timer.SessionTimer(10.0)
        handle_control_key(coordinator, "p", timer)
        handle_control_key(coordinator, "enter", timer)
        assert timer.deadline is None
        assert coordinator.mode is TeleopMode.HOLDING
    finally:
        coordinator.close()


@pytest.mark.parametrize("pause_source", ["manual", "timeout"])
def test_e_from_pause_returns_and_opens_without_leader_alignment(
    monkeypatch, pause_source
):
    now = [100.0]
    monkeypatch.setattr(session_timer.time, "monotonic", lambda: now[0])
    coordinator, left, right = build_home()
    try:
        coordinator.connect()
        coordinator.startup_home_complete = True
        coordinator.mode = TeleopMode.ACTIVE
        left.q[0] += 0.15
        right.q[0] -= 0.12
        left.gripper_width = right.gripper_width = 0.02
        timer = session_timer.SessionTimer(1.0)
        if pause_source == "manual":
            handle_control_key(coordinator, "p", timer)
        else:
            now[0] += 1.0
            assert timer.pause_if_expired(coordinator)
        assert coordinator.mode is TeleopMode.HOLDING
        monkeypatch.setattr(
            coordinator, "read_leaders", lambda: pytest.fail("home must not read GELLO")
        )
        assert handle_control_key(coordinator, "e", timer)
        assert coordinator.mode is TeleopMode.HOME_PENDING
        for _ in range(800):
            now[0] += 0.01
            assert not timer.pause_if_expired(coordinator)
            done = coordinator.home_once()
            for client in (left, right):
                if client.commands:
                    client.q = np.array(client.commands[-1]["q_target"])
            if done:
                break
        assert done
        assert coordinator.mode is TeleopMode.HOLDING
        assert coordinator.startup_home_complete
        assert not coordinator.exit_after_home
        for client, target in zip((left, right), coordinator.home_targets):
            assert client.q == pytest.approx(target)
            assert client.gripper_width == pytest.approx(0.08)
            assert not client.stopped
            assert all(cmd["motion_profile"] != "teleop" for cmd in client.commands)
    finally:
        coordinator.close()
