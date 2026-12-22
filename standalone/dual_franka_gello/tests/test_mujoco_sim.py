# Copyright 2026 The RPent Authors.

from __future__ import annotations

import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest

pytest.importorskip("mujoco")
pytest.importorskip("dm_control")

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))

from dual_franka_gello.mujoco_sim import DualPandaMujoco  # noqa: E402

INITIAL_Q = np.array(
    [
        0.0,
        -0.6283185307179586,
        0.0,
        -2.5132741228718345,
        0.0,
        1.8849555921538759,
        np.pi / 4,
    ]
)


def test_dual_panda_scene_and_paired_client_protocol() -> None:
    simulation = DualPandaMujoco(
        initial_q=INITIAL_Q,
        base_separation_m=0.8,
    )
    left = simulation.client("left", controller_id="test")
    right = simulation.client("right", controller_id="test")

    left.claim()
    right.claim()
    left_target = INITIAL_Q + np.array([0.1, 0, 0, 0, 0, 0, 0])
    right_target = INITIAL_Q - np.array([0.1, 0, 0, 0, 0, 0, 0])
    left.command(
        left_target.tolist(),
        0.04,
        state_sequence=0,
        pair_sequence=7,
    )
    right.command(
        right_target.tolist(),
        0.06,
        state_sequence=0,
        pair_sequence=7,
    )
    simulation.step()

    left_state = left.state()
    right_state = right.state()
    assert left_state["applied_pair_sequence"] == 7
    assert right_state["applied_pair_sequence"] == 7
    assert left_state["q_reference"] == pytest.approx(left_target)
    assert right_state["q_reference"] == pytest.approx(right_target)
    assert simulation.model.nu == 16
    assert simulation.model.nq == 18
    expected_mount_rotation = np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]])
    for side in ("left", "right"):
        body_id = mujoco.mj_name2id(
            simulation.model, mujoco.mjtObj.mjOBJ_BODY, f"{side}_mount"
        )
        assert simulation.data.xmat[body_id].reshape(3, 3) == pytest.approx(
            expected_mount_rotation
        )


def test_preview_tracks_both_arms_without_paired_command_sequence() -> None:
    simulation = DualPandaMujoco(
        initial_q=INITIAL_Q,
        base_separation_m=0.8,
    )
    left_target = INITIAL_Q + np.array([0.1, 0, 0, 0, 0, 0, 0])
    right_target = INITIAL_Q - np.array([0.1, 0, 0, 0, 0, 0, 0])

    simulation.preview(left_target, right_target, 0.04, 0.06)
    simulation.step()

    left_state = simulation.state("left")
    right_state = simulation.state("right")
    assert left_state["q_reference"] == pytest.approx(left_target)
    assert right_state["q_reference"] == pytest.approx(right_target)
    assert left_state["applied_pair_sequence"] == 0
    assert right_state["applied_pair_sequence"] == 0


def test_home_profile_keeps_hand_then_home_open_releases_it():
    simulation = DualPandaMujoco(initial_q=INITIAL_Q)
    client = simulation.client("left")
    client.claim()
    client.command(INITIAL_Q.tolist(), 0.02, state_sequence=0, pair_sequence=1)
    client.command(
        INITIAL_Q.tolist(),
        0.08,
        state_sequence=0,
        pair_sequence=2,
        motion_profile="home",
    )
    assert simulation._gripper_width["left"] == 0.02
    client.command(
        INITIAL_Q.tolist(),
        0.08,
        state_sequence=0,
        pair_sequence=3,
        motion_profile="home_open",
    )
    simulation.step()
    assert simulation._gripper_width["left"] == 0.08
    assert client.state()["home_open_supported"]
    assert client.state()["q_reference"] == pytest.approx(INITIAL_Q)


def test_headless_home_track_pause_and_return_exit(monkeypatch):
    from dual_franka_gello.coordinator import (
        CoordinatorConfig,
        DualTeleopCoordinator,
        TeleopMode,
    )

    from standalone.dual_franka_gello.tests.test_coordinator import FakeLeader

    clock = [100.0]
    monkeypatch.setattr("time.monotonic", lambda: clock[0])
    simulation = DualPandaMujoco(initial_q=INITIAL_Q)
    clients = [simulation.client(side) for side in ("left", "right")]
    leaders = [FakeLeader(np.r_[INITIAL_Q, 0.75]) for _ in clients]
    coordinator = DualTeleopCoordinator(
        *clients,
        *leaders,
        CoordinatorConfig(),
        home_targets=(INITIAL_Q.tolist(), INITIAL_Q.tolist()),
    )

    def advance_return():
        for index in range(5000):
            clock[0] += float(simulation.model.opt.timestep)
            simulation.step()
            if index % 5 == 0 and coordinator.home_once():
                return
        pytest.fail(f"simulated return did not finish: {coordinator.mode}")

    try:
        simulation.step()
        coordinator.connect()
        coordinator.request_home()
        advance_return()
        assert coordinator.mode is TeleopMode.HOLDING
        coordinator.enable()
        assert coordinator.mode is TeleopMode.ACTIVE
        for index in range(750):
            clock[0] += float(simulation.model.opt.timestep)
            simulation.step()
            if index % 5 == 0:
                coordinator.command_once()
        assert all(c.state()["gripper_width"] < 0.04 for c in clients)
        coordinator.pause()
        coordinator.enable()
        assert coordinator.mode is TeleopMode.ACTIVE
        coordinator.request_exit()
        advance_return()
        assert coordinator.mode is TeleopMode.STOPPED
        assert all(c.state()["gripper_width"] >= 0.079 for c in clients)
    finally:
        coordinator.close()
