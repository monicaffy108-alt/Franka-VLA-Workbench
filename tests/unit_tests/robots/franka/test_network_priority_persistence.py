# Copyright 2026 The RPent Authors. Apache-2.0.
"""Boot restoration tests without systemd, root writes, or scheduler changes."""

import json
import os
import stat
from contextlib import nullcontext
from pathlib import Path
from types import SimpleNamespace

import pytest

from robots.franka import fix_fci_network_priority as setup
from robots.franka import install_network_priority_service as installer


class _RootOwnedOs:
    """Stand-in for ``setup.os`` that reports a root-owned regular file.

    Patching ``os.fstat`` on the shared ``os`` module would also replace the
    call that pytest's own capture machinery makes; scoping the fake to the
    module under test keeps the patch local.
    """

    def __init__(self, mode: int) -> None:
        self._mode = mode

    def __getattr__(self, name: str):
        return getattr(os, name)

    def fstat(self, _fd: int) -> SimpleNamespace:
        return SimpleNamespace(st_uid=0, st_mode=stat.S_IFREG | self._mode)


@pytest.fixture
def boot(monkeypatch, tmp_path):
    config = tmp_path / "config.json"
    config.write_text(json.dumps({"robot_ip": "192.0.2.60"}))
    monkeypatch.setattr(setup, "os", _RootOwnedOs(0o644))
    monkeypatch.setattr(setup, "setup_lock", nullcontext)
    monkeypatch.setattr(setup, "require_no_bridge", lambda: None)
    return config


def test_boot_rediscovers_threads_after_route_becomes_ready(boot, monkeypatch):
    snapshots = iter([RuntimeError("not ready"), {"threads": [10]}, {"threads": [20]}])
    applied, waits = [], []

    def discover(ip):
        assert ip == "192.0.2.60"
        result = next(snapshots)
        if isinstance(result, Exception):
            raise result
        return result

    monkeypatch.setattr(setup, "discover_local", discover)
    monkeypatch.setattr(setup.time, "sleep", waits.append)
    monkeypatch.setattr(setup, "apply", lambda state: applied.append(state))
    setup.boot_prepare(boot)
    assert waits == [1]
    assert applied == [{"threads": [20]}]


def test_boot_refuses_active_bridge_without_retrying_mutation(boot, monkeypatch):
    monkeypatch.setattr(setup, "discover_local", lambda ip: {})

    def active():
        raise RuntimeError("control active")

    monkeypatch.setattr(setup, "require_no_bridge", active)
    monkeypatch.setattr(setup, "apply", lambda state: pytest.fail("must not mutate"))
    with pytest.raises(RuntimeError, match="control active"):
        setup.boot_prepare(boot)


def test_boot_readiness_wait_is_bounded(boot, monkeypatch):
    ticks = iter([0, 61])
    monkeypatch.setattr(setup.time, "monotonic", lambda: next(ticks))

    def missing(ip):
        raise RuntimeError("no route")

    monkeypatch.setattr(setup, "discover_local", missing)
    with pytest.raises(RuntimeError, match="no route"):
        setup.boot_prepare(boot)


def test_boot_rejects_user_writable_config(boot, monkeypatch):
    monkeypatch.setattr(setup, "os", _RootOwnedOs(0o666))
    with pytest.raises(RuntimeError, match="root-owned"):
        setup.boot_prepare(boot)


def test_install_enables_next_boot_without_starting_service(monkeypatch):
    writes, commands = {}, []
    monkeypatch.setattr(installer.os, "geteuid", lambda: 0)
    monkeypatch.setattr("sys.argv", ["install", "--robot-ip", "192.0.2.60"])
    monkeypatch.setattr(
        installer, "install_file", lambda p, data: writes.update({p: data})
    )
    monkeypatch.setattr(
        installer.subprocess, "run", lambda cmd, **kw: commands.append(cmd)
    )
    installer.main()
    assert commands == [
        ["systemctl", "daemon-reload"],
        ["systemctl", "enable", installer.SERVICE],
    ]
    assert json.loads(writes[installer.CONFIG])["robot_ip"] == "192.0.2.60"
    assert b"/usr/local/libexec/rpent-fci-network.py" in writes[installer.UNIT]
    assert b"/home/" not in writes[installer.UNIT]
    assert b"ExecStop=" not in writes[installer.UNIT]


def test_installer_requires_root_and_valid_ip(monkeypatch):
    monkeypatch.setattr(installer.os, "geteuid", lambda: 1000)
    monkeypatch.setattr("sys.argv", ["install", "--robot-ip", "192.0.2.60"])
    monkeypatch.setattr(
        installer, "install_file", lambda *a: pytest.fail("must not write")
    )
    with pytest.raises(SystemExit):
        installer.main()


def test_unit_does_not_start_control_or_periodically_reapply():
    text = (Path(installer.HERE) / "systemd" / installer.SERVICE).read_text()
    assert "Type=oneshot" in text
    assert "After=network-online.target" in text
    assert "--boot-config /etc/rpent/fci-network.json" in text
    assert "WantedBy=multi-user.target" in text
    assert "Restart=" not in text
    assert "--enable-motion" not in text
