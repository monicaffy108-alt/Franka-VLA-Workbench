# Copyright 2026 The RPent Authors. Apache-2.0.
"""Offline tests for sudo preparation; scheduler changes are always faked."""

import json
import os
from types import SimpleNamespace

import pytest

from robots.franka import fix_fci_network_priority as setup


@pytest.fixture
def scheduling(monkeypatch, tmp_path):
    threads = [
        {
            "tid": 10,
            "name": "ksoftirqd/15",
            "start": "123",
            "policy": os.SCHED_OTHER,
            "priority": 0,
        },
        {
            "tid": 11,
            "name": "irq/151-nic",
            "start": "456",
            "policy": os.SCHED_FIFO,
            "priority": 50,
        },
    ]
    state = {"threads": threads, "irqs": [], "boot_id": "boot"}
    values = {t["tid"]: (t["policy"], t["priority"]) for t in threads}
    monkeypatch.setattr(setup, "identity", lambda thread: None)
    monkeypatch.setattr(setup, "scheduling", values.__getitem__)
    monkeypatch.setattr(setup.os, "sched_get_priority_max", lambda policy: 99)
    writes = []

    def write(tid, policy, param):
        writes.append((tid, policy, param.sched_priority))
        values[tid] = (policy, param.sched_priority)

    monkeypatch.setattr(setup.os, "sched_setscheduler", write)
    return state, values, writes


def test_apply_saves_original_values_and_explicit_rollback_restores(
    scheduling, tmp_path
):
    state, values, writes = scheduling
    folder = setup.apply(state, tmp_path)
    record = json.loads((folder / "network_priority.json").read_text())
    assert record["changes"] == state["threads"]
    assert record["target_priority"] == 99
    assert all(value == (os.SCHED_FIFO, 99) for value in values.values())
    assert len(writes) == 2
    setup.restore_changes(record["changes"], 99)
    assert values == {10: (os.SCHED_OTHER, 0), 11: (os.SCHED_FIFO, 50)}


def test_partial_permission_failure_rolls_back(scheduling, monkeypatch, tmp_path):
    state, values, writes = scheduling
    original = setup.os.sched_setscheduler

    def denied(tid, policy, param):
        if tid == 11 and param.sched_priority == 99:
            raise PermissionError("denied")
        original(tid, policy, param)

    monkeypatch.setattr(setup.os, "sched_setscheduler", denied)
    with pytest.raises(PermissionError):
        setup.apply(state, tmp_path)
    assert values == {10: (os.SCHED_OTHER, 0), 11: (os.SCHED_FIFO, 50)}
    assert len(writes) == 2
    assert len(list(tmp_path.glob("*/network_priority.json"))) == 1


def test_already_configured_does_not_write_or_replace_backup(scheduling, tmp_path):
    state, values, writes = scheduling
    for thread in state["threads"]:
        thread.update(policy=os.SCHED_FIFO, priority=99)
        values[thread["tid"]] = (os.SCHED_FIFO, 99)
    assert setup.apply(state, tmp_path) is None
    assert not writes
    assert not list(tmp_path.iterdir())


def test_unknown_scheduler_rejected_before_changes(scheduling, tmp_path):
    state, values, writes = scheduling
    state["threads"][1]["priority"] = 75
    values[11] = (os.SCHED_FIFO, 75)
    with pytest.raises(RuntimeError, match="Unexpected scheduler"):
        setup.apply(state, tmp_path)
    assert not writes


def test_root_discovery_drops_privileges_before_running_local_binary(
    monkeypatch, tmp_path
):
    monkeypatch.setattr(setup.os, "geteuid", lambda: 0)
    monkeypatch.setenv("SUDO_UID", "1000")
    monkeypatch.setattr(
        setup.pwd,
        "getpwuid",
        lambda uid: SimpleNamespace(pw_gid=1000, pw_dir="/home/operator"),
    )
    calls = []
    monkeypatch.setattr(setup, "validate_discovery", lambda state, ip: None)
    monkeypatch.setattr(
        setup.subprocess,
        "run",
        lambda *a, **kw: calls.append((a, kw)) or SimpleNamespace(stdout="{}"),
    )
    assert setup.discover(tmp_path / "bridge", "192.0.2.60") == {}
    args, options = calls[0]
    assert args[0][-2:] == ["--network-status", "192.0.2.60"]
    assert options["user"] == 1000
    assert options["group"] == 1000
    assert options["extra_groups"] == []


def test_nonroot_apply_rejected_without_discovery(monkeypatch):
    monkeypatch.setattr(setup.os, "geteuid", lambda: 1000)
    monkeypatch.setattr("sys.argv", ["setup", "--robot-ip", "192.0.2.60", "--apply"])
    monkeypatch.setattr(setup, "discover", lambda *a: pytest.fail("must not discover"))
    with pytest.raises(SystemExit):
        setup.main()


def test_rollback_refuses_later_scheduler_changes(scheduling):
    state, values, writes = scheduling
    values[10] = (os.SCHED_FIFO, 75)
    with pytest.raises(RuntimeError, match="Scheduler changed externally"):
        setup.restore_changes([state["threads"][0]], 99)
    assert values[10] == (os.SCHED_FIFO, 75)
    assert not writes


def test_kernel_identity_failure_prevents_writes(scheduling, monkeypatch, tmp_path):
    state, _, writes = scheduling

    def reused(thread):
        raise RuntimeError("thread identity changed")

    monkeypatch.setattr(setup, "identity", reused)
    with pytest.raises(RuntimeError, match="identity"):
        setup.apply(state, tmp_path)
    assert not writes


def test_local_check_never_runs_bridge(monkeypatch, capsys):
    monkeypatch.setattr(
        "sys.argv",
        ["setup", "--robot-ip", "192.0.2.10", "--local-discovery", "--check"],
    )
    state = {"threads": [{"policy": os.SCHED_FIFO, "priority": 99}]}
    monkeypatch.setattr(setup, "discover_local", lambda address: state)
    monkeypatch.setattr(
        setup, "discover", lambda *args: pytest.fail("must not execute bridge")
    )
    setup.main()
    assert json.loads(capsys.readouterr().out) == state


@pytest.mark.parametrize("mock", [False, True])
def test_standalone_daemon_blocks_preparation_unless_mock(tmp_path, mock):
    proc = tmp_path / "123"
    proc.mkdir()
    args = b"/path/dual_franka_arm_daemon\0--config\0arm.json\0"
    if mock:
        args += b"--mock\0"
    (proc / "cmdline").write_bytes(args)
    if mock:
        setup.require_no_bridge(tmp_path)
    else:
        with pytest.raises(RuntimeError, match="robot control PID 123"):
            setup.require_no_bridge(tmp_path)
