# Copyright 2026 The RPent Authors.
# SPDX-License-Identifier: Apache-2.0
"""Offline launcher preflight; no privileged scheduler operations."""

import fcntl
import json
import os
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
import set_fci_network_priority as network  # noqa: E402


@pytest.fixture
def preparation(tmp_path, monkeypatch):
    lock = tmp_path / "network.lock"
    lock.touch(mode=0o644)
    monkeypatch.setattr(network, "LOCK", lock)
    real_fstat = os.fstat

    def owned_by_root(fd):
        info = real_fstat(fd)
        return SimpleNamespace(st_mode=info.st_mode, st_uid=0, st_nlink=info.st_nlink)

    monkeypatch.setattr(network.os, "fstat", owned_by_root)
    state = {
        "interface": "test0",
        "threads": [{"name": "ksoftirqd/16", "tid": 114, "priority": 99}],
    }
    ready = [True]
    checked = []
    applied = []

    def check(address):
        checked.append(address)
        return subprocess.CompletedProcess(
            [], 0 if ready[0] else 1, json.dumps(state), "not FIFO99"
        )

    def apply(command, **kwargs):
        applied.append(command)
        ready[0] = True
        return subprocess.CompletedProcess(command, 0)

    monkeypatch.setattr(network, "check_priority", check)
    monkeypatch.setattr(network.subprocess, "run", apply)
    return lock, ready, checked, applied


def test_ready_pair_checks_both_and_holds_lock_until_exit(preparation):
    lock, _, checked, applied = preparation
    with network.network_priority_session(["192.0.2.10", "192.0.2.30"]):
        with lock.open() as file:
            with pytest.raises(BlockingIOError):
                fcntl.flock(file, fcntl.LOCK_EX | fcntl.LOCK_NB)
    with lock.open() as file:
        fcntl.flock(file, fcntl.LOCK_EX | fcntl.LOCK_NB)
    assert checked == ["192.0.2.10", "192.0.2.30"] * 2
    assert not applied


def test_same_nic_is_prepared_once(preparation):
    _, ready, _, applied = preparation
    ready[0] = False
    with network.network_priority_session(["192.0.2.10", "192.0.2.30"]):
        pass
    assert len(applied) == 1
    assert applied[0][0] == "sudo"
    assert "--local-discovery" in applied[0]
    assert applied[0][-1] == "--apply"


def test_failed_preparation_does_not_enter_session(preparation, monkeypatch):
    _, ready, _, _ = preparation
    ready[0] = False

    def denied(*args, **kwargs):
        raise subprocess.CalledProcessError(1, args[0])

    monkeypatch.setattr(network.subprocess, "run", denied)
    with pytest.raises(subprocess.CalledProcessError):
        with network.network_priority_session(["192.0.2.10"]):
            pytest.fail("must not launch")


def test_changed_priority_under_lock_refuses_launch(preparation, monkeypatch):
    calls = []
    original = network.check_priority

    def changed(address):
        calls.append(address)
        if len(calls) > 1:
            return subprocess.CompletedProcess([], 1, "", "IRQ CPU changed")
        return original(address)

    monkeypatch.setattr(network, "check_priority", changed)
    with pytest.raises(RuntimeError, match="启动前发生变化"):
        with network.network_priority_session(["192.0.2.10"]):
            pytest.fail("must not launch")


def test_existing_control_lock_is_preserved(preparation):
    lock, _, _, _ = preparation
    with lock.open() as file:
        fcntl.flock(file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        with pytest.raises(RuntimeError, match="占用 FCI 调度锁"):
            with network.network_priority_session(["192.0.2.10"]):
                pytest.fail("must not launch")


def test_both_supplied_arm_configs_use_fifo99():
    config = Path(__file__).resolve().parents[1] / "config"
    for side, cpu in [("left", 4), ("right", 6)]:
        settings = json.loads((config / f"arm.{side}.json").read_text())
        assert settings["realtime"] == {"control_cpu": cpu, "priority": 99}
