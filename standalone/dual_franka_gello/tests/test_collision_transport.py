# Copyright 2026 The RPent Authors.
# SPDX-License-Identifier: Apache-2.0
"""Exercise congestion and malformed local monitoring messages offline."""

import json
import socket
import sys
import time
from pathlib import Path

import pytest

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "python"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from dual_franka_gello.collision import (  # noqa: E402
    CollisionConfig,
    CollisionFeedback,
    CollisionProcess,
    CollisionResultPublisher,
    send_latest,
)
from dual_franka_gello.coordinator import TeleopMode  # noqa: E402
from run_collision_monitor import latest_sample  # noqa: E402
from test_coordinator import build  # noqa: E402


@pytest.fixture
def channel():
    a, b = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
    a.setblocking(False)
    b.setblocking(False)
    yield a, b
    a.close()
    b.close()


@pytest.mark.parametrize(
    "payload", [b"[]", b"null", b"0", b'"oops"', b"{", b"\xff", b""]
)
def test_bad_result_pauses_without_raising_or_stopping_daemons(channel, payload):
    a, b = channel
    reader = CollisionFeedback(a)
    coordinator, left, right, _, _ = build()
    try:
        coordinator.connect()
        coordinator.enable()
        assert coordinator.mode is TeleopMode.ACTIVE
        coordinator.collision = reader
        b.send(payload)
        assert not coordinator.check_collision()
        assert coordinator.mode is TeleopMode.HOLDING
        assert "feedback failed" in coordinator.collision_pause_reason
        assert left.holds and right.holds
        assert not left.stopped and not right.stopped
    finally:
        coordinator.close()


@pytest.mark.parametrize(
    "field,value",
    [
        ("sequence", True),
        ("sequence", 0),
        ("sequence", 2),
        ("sample_mono_s", True),
        ("sample_mono_s", "10"),
        ("sample_mono_s", -1),
        ("sample_mono_s", float("nan")),
        ("sample_mono_s", 10**400),
        ("collision", 1),
    ],
)
def test_malformed_fields_never_authorize_resume(channel, field, value):
    a, b = channel
    reader = CollisionFeedback(a)
    reader.sequence = 1
    result = {
        "op": "result",
        "sequence": 1,
        "sample_mono_s": time.monotonic(),
        "collision": False,
    }
    result[field] = value
    b.send(json.dumps(result).encode())
    assert "feedback failed" in reader.reason(rearm=True)


def result(sequence, collision):
    return {
        "op": "result",
        "sequence": sequence,
        "sample_mono_s": time.monotonic(),
        "collision": collision,
        "pairs": [],
    }


def drain(sock):
    values = []
    while True:
        try:
            values.append(json.loads(sock.recv(65536)))
        except BlockingIOError:
            return values


def test_pending_violation_is_retried_before_latest_clear_without_new_samples(channel):
    worker, coordinator = channel
    filler = {"op": "filler", "data": "x" * 4096}
    while send_latest(worker, filler):
        pass
    publisher = CollisionResultPublisher(worker)
    violation = result(1, True)
    publisher.submit(violation)
    for sequence in range(2, 100):
        publisher.submit(result(sequence, False))
    assert publisher.pending
    drain(coordinator)
    # No submit()/new sample: a timer tick alone delivers the retained result.
    publisher.flush()
    received = drain(coordinator)
    assert [(r["sequence"], r["collision"]) for r in received] == [
        (1, True),
        (99, False),
    ]
    assert received[0]["sample_mono_s"] == violation["sample_mono_s"]
    assert not publisher.pending
    reader = CollisionFeedback(coordinator)
    reader.sequence = 99
    for message in received:
        send_latest(worker, message)
    assert "margin violated" in reader.reason()
    assert reader.reason(rearm=True) is None


def test_latest_snapshot_drain_does_not_check_the_middle_of_a_backlog(channel):
    source, worker = channel
    for sequence in range(1, 65):
        assert send_latest(
            source,
            {"op": "sample", "sequence": sequence, "sample_mono_s": time.monotonic()},
        )
    assert latest_sample(worker) is None  # first 32 still leave unread newer states
    assert latest_sample(worker)["sequence"] == 64


@pytest.mark.parametrize(
    "sample",
    [
        [],
        None,
        {"op": "sample", "sequence": True},
        {"op": "sample", "sequence": 1, "sample_mono_s": float("nan")},
    ],
)
def test_invalid_sample_cannot_be_selected(channel, sample):
    source, worker = channel
    source.send(json.dumps(sample).encode())
    with pytest.raises(ValueError):
        latest_sample(worker)


def test_failed_config_write_closes_owned_socket_and_log(tmp_path, monkeypatch):
    opened = []
    real_socketpair = socket.socketpair
    original_open = Path.open

    def pair(*args):
        sockets = real_socketpair(*args)
        opened.extend(sockets)
        return sockets

    def files(path, *args, **kwargs):
        if path.name == "collision.config.json":
            raise OSError("simulated full filesystem")
        stream = original_open(path, *args, **kwargs)
        opened.append(stream)
        return stream

    monkeypatch.setattr(socket, "socketpair", pair)
    monkeypatch.setattr(Path, "open", files)
    with pytest.raises(OSError, match="full filesystem"):
        CollisionProcess(vars(CollisionConfig(viewer=False)), [0], tmp_path)
    assert all(obj.fileno() == -1 for obj in opened if isinstance(obj, socket.socket))
    assert all(obj.closed for obj in opened if not isinstance(obj, socket.socket))


def test_cancelled_startup_stops_waiting_before_spawning(tmp_path, monkeypatch):
    import subprocess

    monkeypatch.setattr(
        subprocess, "Popen", lambda *a, **kw: pytest.fail("cancelled before spawn")
    )
    with pytest.raises(InterruptedError, match="cancelled"):
        CollisionProcess(
            vars(CollisionConfig(viewer=False)), [0], tmp_path, cancelled=lambda: True
        )


def test_launcher_cancel_during_monitor_startup_preserves_interrupt_exit_code(
    tmp_path, monkeypatch
):
    import signal

    import start_dual_teleop as launcher

    def interrupted(*args, cancelled, **kwargs):
        signal.raise_signal(signal.SIGINT)
        assert cancelled()
        raise InterruptedError("cancelled")

    monkeypatch.setattr(launcher, "check_endpoint", lambda path: None)
    monkeypatch.setattr(launcher, "CollisionProcess", interrupted)
    assert (
        launcher.launch(
            {"left": ["unused-left"], "right": ["unused-right"]},
            ["unused-coordinator"],
            {
                "left": {"socket": str(tmp_path / "left")},
                "right": {"socket": str(tmp_path / "right")},
            },
            tmp_path,
            diagnostics=False,
            collision_config=vars(CollisionConfig()),
            collision_cpus=[0],
        )
        == 130
    )
