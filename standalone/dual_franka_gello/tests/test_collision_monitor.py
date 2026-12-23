# Copyright 2026 The RPent Authors.
# SPDX-License-Identifier: Apache-2.0
"""Offline checks for geometry, nonblocking feedback and existing HOLD integration."""

from __future__ import annotations

import json
import socket
import sys
import time
from pathlib import Path

import numpy as np
import pytest

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "python"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from dual_franka_gello.collision import (  # noqa: E402
    CollisionConfig,
    CollisionFeedback,
    send_latest,
)
from dual_franka_gello.coordinator import TeleopMode  # noqa: E402
from test_coordinator import build, build_home  # noqa: E402

INITIAL = [0, -np.pi / 5, 0, -4 * np.pi / 5, 0, 3 * np.pi / 5, np.pi / 4]


def sample(sequence=1):
    return {
        "op": "sample",
        "sequence": sequence,
        "sample_mono_s": time.monotonic(),
        "q": [INITIAL, INITIAL],
        "width": [0.08, 0.08],
    }


@pytest.fixture
def feedback():
    left, right = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
    right.setblocking(False)
    reader = CollisionFeedback(left)
    yield reader, right
    reader.close()
    right.close()


def report(reader, writer, collision=False, age=0):
    reader.sequence += 1
    send_latest(
        writer,
        {
            "op": "result",
            "sequence": reader.sequence,
            "sample_mono_s": time.monotonic() - age,
            "collision": collision,
            "pairs": ["left/hand--right/hand"] if collision else [],
        },
    )


def test_first_feedback_required_and_clear_report_cannot_erase_an_unhandled_collision(
    feedback,
):
    reader, writer = feedback
    assert reader.reason() is not None
    report(reader, writer)
    assert reader.reason() is None
    report(reader, writer, True)
    report(reader, writer, False)
    assert "margin" in reader.reason()
    assert reader.reason(rearm=True) is None


def test_old_sample_and_fresh_publication_do_not_renew_permission(feedback):
    reader, writer = feedback
    report(reader, writer, age=0.6)
    assert "timeout" in reader.reason()
    report(reader, writer)
    assert reader.reason() is not None
    assert reader.reason(rearm=True) is None


def test_missing_worker_is_a_pause_reason_not_an_exception(feedback):
    reader, writer = feedback
    writer.close()
    reader.observe(
        (
            {
                "q": INITIAL,
                "gripper_width": 0.08,
                "state_sample_mono_s": time.monotonic(),
                "gripper_sample_mono_s": time.monotonic(),
            },
        )
        * 2
    )
    assert reader.reason() is not None


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), -0.001])
def test_invalid_margin_rejected(bad):
    with pytest.raises(ValueError):
        CollisionConfig(security_margin_m=bad)


@pytest.mark.parametrize(
    "phase",
    [
        TeleopMode.ACTIVE,
        TeleopMode.ALIGNING,
        TeleopMode.HOMING,
        TeleopMode.OPENING,
        TeleopMode.HOME_PENDING,
    ],
)
def test_collision_pauses_without_shutdown_return_or_opening(feedback, phase):
    reader, writer = feedback
    coordinator, left, right, _, _ = build()
    coordinator.collision = reader
    try:
        coordinator.connect()
        report(reader, writer)
        coordinator.enable()
        coordinator.mode = phase
        coordinator.exit_after_home = True
        before = [len(c.commands) for c in (left, right)]
        report(reader, writer, True)
        assert not coordinator.check_collision()
        assert coordinator.mode is TeleopMode.HOLDING
        assert not coordinator.exit_after_home
        assert coordinator.home_paths is None
        assert [len(c.commands) for c in (left, right)] == before
        assert all(c.holds and not c.stopped for c in (left, right))
        with pytest.raises(RuntimeError, match="collision monitor"):
            coordinator.enable()
        report(reader, writer)
        assert not coordinator.check_collision()  # still paused until Enter
        coordinator.enable()
        assert coordinator.mode is TeleopMode.ACTIVE
    finally:
        coordinator.close()


def test_collision_arriving_during_command_tick_prevents_target_dispatch(feedback):
    reader, writer = feedback
    coordinator, left, right, _, _ = build()
    coordinator.collision = reader
    try:
        coordinator.connect()
        report(reader, writer)
        coordinator.enable()
        report(reader, writer, True)
        coordinator.command_once()
        assert not left.commands and not right.commands
        assert coordinator.mode is TeleopMode.HOLDING
        assert not left.stopped and not right.stopped
    finally:
        coordinator.close()


def test_missing_feedback_during_exit_home_cancels_return_and_keeps_daemons(feedback):
    reader, writer = feedback
    coordinator, left, right, _, _ = build()
    coordinator.collision = reader
    coordinator.home_targets = (np.zeros(7), np.zeros(7))
    try:
        coordinator.connect()
        report(reader, writer)
        coordinator.request_exit()
        assert coordinator.exit_after_home
        report(reader, writer, age=0.7)
        assert not coordinator.home_once()
        assert coordinator.mode is TeleopMode.HOLDING
        assert not coordinator.exit_after_home
        assert not left.stopped and not right.stopped
        coordinator.request_home()
        assert coordinator.mode is TeleopMode.HOLDING
    finally:
        coordinator.close()


@pytest.fixture
def geometry():
    pytest.importorskip("mujoco")
    pytest.importorskip("dm_control")
    from dual_franka_gello.collision_geometry import CollisionGeometry

    return CollisionGeometry(CollisionConfig(viewer=False))


def test_no_same_arm_pairs_and_initial_hand_closing_is_clear(geometry):
    model = geometry.model
    for a, b in geometry.pairs:
        names = [model.body(int(model.geom_bodyid[g])).name for g in (a, b)]
        assert not (
            all("/" in n for n in names)
            and names[0].split("/")[0] == names[1].split("/")[0]
        )
    for width in (0, 0.04, 0.08):
        measured = sample()
        measured["width"] = [width, width]
        assert not geometry.check(measured)["collision"]


def test_measured_pose_is_not_advanced_by_dynamics(geometry):
    measured = sample()
    measured["q"][0] = list(INITIAL)
    measured["q"][0][0] = 0.2
    geometry.check(measured)
    assert geometry.data.qpos[geometry.qpos] == pytest.approx(np.asarray(measured["q"]))
    assert geometry.data.time == 0


def test_cross_arm_overlap_and_table_contact_are_detected(geometry):
    model = geometry.model
    model.body_pos[model.body("right_mount").id] = model.body_pos[
        model.body("left_mount").id
    ]
    result = geometry.check(sample())
    assert result["collision"]
    assert any(
        p["bodies"][0].startswith("left/") and p["bodies"][1].startswith("right/")
        for p in result["pairs"]
    )
    model.body_pos[model.body("right_mount").id, 0] = 0.4
    model.geom_pos[model.geom("tabletop").id, 2] = 0.4
    result = geometry.check(sample())
    assert any("tabletop" in p["geoms"] for p in result["pairs"])


def test_geometry_margin_is_configurable(geometry):
    from dual_franka_gello.collision_geometry import CollisionGeometry

    near = CollisionGeometry(CollisionConfig(viewer=False, security_margin_m=0.5))
    assert not geometry.check(sample())["collision"]
    assert near.check(sample())["collision"]
    assert all(p["distance_m"] <= 0.5 for p in near.check(sample())["pairs"])


@pytest.mark.parametrize(
    "key,value", [("q", [[float("nan")] * 7] * 2), ("width", [-1, 0.08])]
)
def test_invalid_measured_geometry_fails_instead_of_publishing_clear(
    geometry, key, value
):
    measured = sample()
    measured[key] = value
    with pytest.raises(ValueError):
        geometry.check(measured)


def test_cpu_selection_excludes_controls_network_and_smt(monkeypatch):
    from dual_franka_gello.collision import select_cpus

    monkeypatch.setattr("os.sched_getaffinity", lambda pid: set(range(8)))
    monkeypatch.setattr(
        Path,
        "read_text",
        lambda p: {"cpu0": "0,4", "cpu1": "1,5", "cpu2": "2,6"}[p.parts[-3]],
    )
    assert select_cpus([1, 2], [0]) == [7]
    monkeypatch.setattr("os.sched_getaffinity", lambda pid: {0, 1, 2, 4, 5, 6})
    with pytest.raises(RuntimeError, match="no CPU"):
        select_cpus([1, 2], [0])


def test_nonblocking_samples_keep_original_feedback_age(feedback):
    reader, writer = feedback
    state = {
        "q": INITIAL,
        "gripper_width": 0.08,
        "state_sample_mono_s": time.monotonic() - 0.01,
        "gripper_sample_mono_s": time.monotonic() - 0.2,
    }
    now = time.monotonic()
    reader.observe((state, state))
    message = json.loads(writer.recv(65536))
    assert message["sample_mono_s"] <= now + 0.01 - 0.2
    # A full socket must not block the coordinator or extend old reports' ages.
    for _ in range(1000):
        reader.observe((state, state))
    assert reader.reason() is not None


def test_monitor_startup_failure_never_launches_arm_daemons(tmp_path, monkeypatch):
    import start_dual_teleop as launcher

    def fail(*args, **kwargs):
        assert callable(kwargs["cancelled"])
        raise RuntimeError("FIFO50 unavailable")

    monkeypatch.setattr(launcher, "CollisionProcess", fail)
    monkeypatch.setattr(launcher, "check_endpoint", lambda p: None)

    def unexpected(*args, **kwargs):
        pytest.fail("arm daemon started before collision monitor was ready")

    monkeypatch.setattr(launcher.subprocess, "Popen", unexpected)
    assert (
        launcher.launch(
            {"left": ["arm-left"], "right": ["arm-right"]},
            ["coordinator"],
            {
                "left": {"socket": str(tmp_path / "l")},
                "right": {"socket": str(tmp_path / "r")},
            },
            tmp_path,
            diagnostics=False,
            collision_config=vars(CollisionConfig()),
            collision_cpus=[7],
        )
        == 1
    )


@pytest.mark.parametrize("latest", ["clear", "collision", "timeout"])
def test_e_after_collision_pause_requires_current_clear_feedback(
    feedback, latest, capsys
):
    from dual_franka_gello.operator_controls import handle_control_key

    reader, writer = feedback
    coordinator, left, right = build_home()
    coordinator.collision = reader
    try:
        coordinator.connect()
        coordinator.mode = TeleopMode.ACTIVE
        report(reader, writer, collision=True)
        assert not coordinator.check_collision()
        assert coordinator.mode is TeleopMode.HOLDING
        report(
            reader,
            writer,
            collision=latest == "collision",
            age=0.7 if latest == "timeout" else 0,
        )
        assert handle_control_key(coordinator, "e")
        if latest == "clear":
            assert coordinator.mode is TeleopMode.HOME_PENDING
            assert coordinator.collision_pause_reason is None
            assert "HOMING:" in capsys.readouterr().out
            coordinator.home_once()
            assert coordinator.mode is TeleopMode.HOMING
        else:
            assert coordinator.mode is TeleopMode.HOLDING
            assert "HOME BLOCKED:" in capsys.readouterr().out
            assert not left.commands and not right.commands
        assert not coordinator.exit_after_home
        assert not left.stopped and not right.stopped
    finally:
        coordinator.close()


@pytest.mark.parametrize("delayed_side", [0, 1])
def test_pair_and_transport_delays_are_included_in_collision_age(
    feedback, monkeypatch, delayed_side
):
    reader, writer = feedback
    coordinator, left, right, _, _ = build()
    clock = [100.0]
    monkeypatch.setattr("time.monotonic", lambda: clock[0])
    left.gripper_age_s = right.gripper_age_s = 0.001
    try:
        coordinator.connect()
        coordinator.collision = reader
        clients = (left, right)
        original_state = clients[delayed_side].state

        def delayed_reply():
            state = original_state()
            clock[0] += 0.180
            return state

        monkeypatch.setattr(clients[delayed_side], "state", delayed_reply)

        # Deterministically exercise both ordering cases without sleep/race timing.
        def paired(a, b):
            calls = (a, b)
            values = [None, None]
            values[1 - delayed_side] = calls[1 - delayed_side]()
            values[delayed_side] = calls[delayed_side]()
            clock[0] += (
                0.020  # Coordinator resumes after an additional scheduling delay.
            )
            return tuple(values)

        monkeypatch.setattr(coordinator, "_parallel", paired)
        coordinator.refresh_states()
        sent = json.loads(writer.recv(65536))
        assert sent["sample_mono_s"] == pytest.approx(99.999)
        send_latest(
            writer,
            {
                "op": "result",
                "sequence": sent["sequence"],
                "sample_mono_s": sent["sample_mono_s"],
                "collision": False,
                "pairs": [],
            },
        )
        clock[0] = 100.600
        assert "timeout" in reader.reason()
    finally:
        coordinator.close()


def test_oldest_hand_timestamp_survives_later_observe(feedback, monkeypatch):
    reader, writer = feedback
    monkeypatch.setattr("time.monotonic", lambda: 11.0)
    reader.observe(
        tuple(
            {
                "q": INITIAL,
                "gripper_width": 0.08,
                "state_sample_mono_s": 10.99,
                "gripper_sample_mono_s": stamp,
            }
            for stamp in (10.2, 10.8)
        )
    )
    sent = json.loads(writer.recv(65536))
    assert sent["sample_mono_s"] == 10.2


def test_computation_and_display_cannot_share_smt_siblings(tmp_path, monkeypatch):
    from dual_franka_gello.collision import CollisionProcess, select_cpus

    monkeypatch.setattr("os.sched_getaffinity", lambda pid: set(range(12)))
    pairs = {str(i): f"{i % 6},{i % 6 + 6}" for i in range(12)}
    original = Path.read_text

    def topology(path, *args, **kwargs):
        if path.name == "thread_siblings_list":
            return pairs[path.parts[-3].removeprefix("cpu")]
        return original(path, *args, **kwargs)

    monkeypatch.setattr(Path, "read_text", topology)
    computation = select_cpus([1, 2], [0])
    display = select_cpus([1, 2] + computation, [0])
    assert computation == [11] and display == [10]
    with pytest.raises(ValueError, match="share a physical CPU"):
        CollisionProcess(vars(CollisionConfig()), [11], tmp_path, [5])
    with pytest.raises(ValueError, match="separate physical CPU"):
        CollisionProcess(vars(CollisionConfig()), [11], tmp_path)


def test_viewer_can_leave_inherited_computation_affinity(monkeypatch):
    from dual_franka_gello.collision import set_monitor_scheduling

    affinity = {0: {11}}
    policies = []
    monkeypatch.setattr("os.sched_getaffinity", lambda pid: affinity[pid])
    monkeypatch.setattr(
        "os.sched_setaffinity", lambda pid, cpus: affinity.update({pid: set(cpus)})
    )
    monkeypatch.setattr(
        "os.sched_setscheduler",
        lambda pid, policy, params: policies.append((pid, params.sched_priority)),
    )
    set_monitor_scheduling([10])
    assert affinity[0] == {10}
    assert policies == [(0, 50)]
