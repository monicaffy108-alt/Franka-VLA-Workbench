# Copyright 2026 The RPent Authors. Apache-2.0.
"""Offline tests for Franka Dashboard operator controls."""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from robots.franka import dashboard


def test_restart_native_env_stops_then_restarts_fixed_unit(monkeypatch):
    calls = []

    class Rpc:
        def call(self, method, **kwargs):
            calls.append(method)
            if method == "env.control_status":
                return {"motion_enabled": False, "busy": False}
            return {"ok": True}

    commands = []

    def run(command, **kwargs):
        commands.append((command, kwargs))
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    monkeypatch.setattr(dashboard.subprocess, "run", run)
    result = dashboard._restart_native_env(Rpc(), timeout_s=1)
    assert commands[0][0] == [
        "systemctl",
        "--user",
        "restart",
        "rpent-native.service",
    ]
    assert calls == [
        "env.control_status",
        "env.stop",
        "healthz",
        "env.control_status",
    ]
    assert result["motion_enabled"] is False
    assert result["motion_restored"] is False


def test_restart_native_env_restores_enabled_motion(monkeypatch):
    calls = []

    class Rpc:
        def call(self, method, **kwargs):
            calls.append((method, kwargs))
            if method == "env.control_status":
                enabled = sum(name == "env.control_status" for name, _ in calls) != 2
                return {"motion_enabled": enabled}
            return None

    monkeypatch.setattr(
        dashboard.subprocess,
        "run",
        lambda *args, **kwargs: SimpleNamespace(returncode=0, stdout="", stderr=""),
    )
    result = dashboard._restart_native_env(Rpc(), timeout_s=1)
    assert result["motion_enabled"] is True
    assert result["motion_restored"] is True
    assert (
        "env.set_motion_enabled",
        {"kwargs": {"enabled": True}, "timeout_s": 10},
    ) in calls


def test_restart_native_env_reports_systemd_failure(monkeypatch):
    class Rpc:
        def call(self, method, **kwargs):
            raise RuntimeError("FCI unavailable")

    monkeypatch.setattr(
        dashboard.subprocess,
        "run",
        lambda *args, **kwargs: SimpleNamespace(
            returncode=1, stdout="", stderr="unit not found"
        ),
    )
    with pytest.raises(RuntimeError, match="unit not found"):
        dashboard._restart_native_env(Rpc(), timeout_s=1)
