# Copyright 2026 The RPent Authors.
# SPDX-License-Identifier: Apache-2.0
"""Exercise USB setup with fake sysfs; never invoke sudo or open real devices."""

from __future__ import annotations

import json
import subprocess
import sys
from contextlib import contextmanager
from pathlib import Path

import pytest

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "python"))
import set_gello_usb_latency as usb  # noqa: E402
import start_dual_teleop as launcher  # noqa: E402


@pytest.fixture
def fake_usb(tmp_path, monkeypatch):
    dev = tmp_path / "dev"
    sysfs = tmp_path / "sys"
    ports, attributes = {}, {}
    for side, number in (("left", 7), ("right", 3)):
        node = dev / f"ttyUSB{number}"
        identity = dev / "serial/by-id" / f"FTDI-{side}"
        identity.parent.mkdir(parents=True, exist_ok=True)
        node.touch()
        identity.symlink_to(node)
        attribute = sysfs / node.name / "latency_timer"
        attribute.parent.mkdir(parents=True)
        attribute.write_text("16\n")
        ports[side] = str(identity)
        attributes[side] = attribute
    discover = usb.discover
    monkeypatch.setattr(
        usb, "discover", lambda ports: discover(ports, dev_root=dev, sys_root=sysfs)
    )
    monkeypatch.setattr(usb.os, "geteuid", lambda: 1000)
    config = {side: {"gello": {"port": path}} for side, path in ports.items()}
    return ports, attributes, config


def test_serial_identity_resolves_reordered_usb_numbers(fake_usb):
    ports, attributes, _ = fake_usb
    devices = usb.discover(ports)
    assert [device.device.name for device in devices] == ["ttyUSB7", "ttyUSB3"]
    usb.apply_latency(devices)
    assert all(path.read_text() == "1\n" for path in attributes.values())


def test_missing_peer_prevents_any_usb_write(fake_usb):
    ports, attributes, _ = fake_usb
    Path(ports["right"]).unlink()
    with pytest.raises(FileNotFoundError):
        usb.apply_latency(usb.discover(ports))
    assert all(path.read_text() == "16\n" for path in attributes.values())


def test_duplicate_ports_rejected(fake_usb):
    ports, _, _ = fake_usb
    ports["right"] = ports["left"]
    with pytest.raises(RuntimeError, match="同一个"):
        usb.discover(ports)


def test_second_write_failure_restores_first_device(fake_usb, monkeypatch):
    ports, attributes, _ = fake_usb
    original = Path.write_text

    def write(path, value, *args, **kwargs):
        if path == attributes["right"] and value == "1\n":
            raise PermissionError("read-only fake sysfs")
        return original(path, value, *args, **kwargs)

    monkeypatch.setattr(Path, "write_text", write)
    with pytest.raises(PermissionError):
        usb.apply_latency(usb.discover(ports))
    assert all(path.read_text() == "16\n" for path in attributes.values())


def test_ready_ports_skip_sudo(fake_usb, monkeypatch):
    _, attributes, config = fake_usb
    for path in attributes.values():
        path.write_text("1\n")
    monkeypatch.setattr(
        usb.subprocess, "run", lambda *a, **k: pytest.fail("sudo called")
    )
    usb.ensure_usb_latency(config)


def test_sudo_receives_both_configured_identities_and_rechecks(fake_usb, monkeypatch):
    ports, attributes, config = fake_usb
    calls = []

    def run(command, *, check):
        calls.append(command)
        assert check is True
        for path in attributes.values():
            path.write_text("1\n")

    monkeypatch.setattr(usb.subprocess, "run", run)
    usb.ensure_usb_latency(config)
    assert len(calls) == 1
    assert calls[0][:3] == ["sudo", "/usr/bin/python3", "-I"]
    for side in usb.SIDES:
        assert calls[0][calls[0].index(f"--{side}-port") + 1] == ports[side]


@pytest.mark.parametrize("failed_process", [True, False])
def test_failed_sudo_or_ineffective_write_prevents_start(
    fake_usb, monkeypatch, failed_process
):
    _, _, config = fake_usb

    def run(command, *, check):
        if failed_process:
            raise subprocess.CalledProcessError(1, command)
        # Even exit code zero must not bypass the actual sysfs recheck.

    monkeypatch.setattr(usb.subprocess, "run", run)
    with pytest.raises(RuntimeError, match="启动已取消"):
        usb.ensure_usb_latency(config)


def test_check_cli_reads_selected_config_without_sudo(fake_usb, tmp_path, monkeypatch):
    _, attributes, config = fake_usb
    path = tmp_path / "custom.json"
    path.write_text(json.dumps(config))
    monkeypatch.setattr(sys, "argv", ["usb", "--config", str(path), "--check"])
    assert usb.main() == 1
    for attribute in attributes.values():
        attribute.write_text("1\n")
    assert usb.main() == 0


@pytest.mark.parametrize("setup_fails", [False, True])
def test_launcher_checks_usb_before_starting_children(
    fake_usb, tmp_path, monkeypatch, setup_fails
):
    ports, _, _ = fake_usb
    config = json.loads((PACKAGE / "config/teleop.example.json").read_text())
    for side in usb.SIDES:
        config[side]["gello"]["port"] = ports[side]
    path = tmp_path / "teleop.json"
    path.write_text(json.dumps(config))
    monkeypatch.setattr(sys, "argv", ["start", "--config", str(path)])
    monkeypatch.setattr(launcher.os, "access", lambda *args: True)
    events = []
    monkeypatch.setattr(
        launcher, "check_endpoint", lambda path: events.append("endpoint")
    )

    def ensure(actual):
        assert actual == config
        events.append("usb")
        if setup_fails:
            raise RuntimeError("fake USB failure")

    def launch(
        *args,
        diagnostics,
        trace_kernel,
        collision_config,
        collision_cpus,
        collision_display_cpus,
    ):
        assert diagnostics is True
        assert trace_kernel is False
        assert collision_config["security_margin_m"] == 0.045
        assert collision_config["fifo_priority"] == 50
        assert collision_cpus == [7]
        assert collision_display_cpus == [8]
        events.append("launch")
        return 0

    @contextmanager
    def network_session(addresses):
        assert addresses == ["172.16.0.10", "172.16.0.30"]
        events.append("network")
        yield

    # This launcher-order test must not inspect/change real NIC scheduling.
    monkeypatch.setattr(launcher, "network_priority_session", network_session)
    monkeypatch.setattr(
        launcher,
        "check_priority",
        lambda address: subprocess.CompletedProcess(
            [], 0, stdout=json.dumps({"irqs": [{"cpu": 0}]})
        ),
    )

    def select_cpus(controls, network):
        assert controls in ([4, 6], [4, 6, 7])
        assert network == [0, 0]
        return [7] if controls == [4, 6] else [8]

    monkeypatch.setattr(launcher, "select_cpus", select_cpus)
    monkeypatch.setattr(launcher, "ensure_usb_latency", ensure)
    monkeypatch.setattr(launcher, "launch", launch)
    assert launcher.main() == int(setup_fails)
    assert events == ["endpoint", "endpoint", "usb"] + (
        [] if setup_fails else ["network", "launch"]
    )
