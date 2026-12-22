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


def test_home_robot_requires_idle_task_and_enabled_motion():
    class Rpc:
        def call(self, method, **kwargs):
            if method == "env.control_status":
                return {"motion_enabled": True, "busy": False}
            return {"ok": True}

    with pytest.raises(RuntimeError, match="Stop the active RPent task"):
        dashboard._home_robot(
            Rpc(), SimpleNamespace(snapshot=lambda: {"state": "running"})
        )

    class DisarmedRpc:
        def call(self, method, **kwargs):
            return {"motion_enabled": False, "busy": False}

    with pytest.raises(RuntimeError, match="Enable Franka motion"):
        dashboard._home_robot(
            DisarmedRpc(), SimpleNamespace(snapshot=lambda: {"state": "idle"})
        )


def test_home_robot_calls_native_home():
    calls = []

    class Rpc:
        def call(self, method, **kwargs):
            calls.append((method, kwargs))
            if method == "env.control_status":
                return {"motion_enabled": True, "busy": False}
            return {"ok": True, "max_joint_error_rad": 0.01}

    result = dashboard._home_robot(
        Rpc(), SimpleNamespace(snapshot=lambda: {"state": "idle"})
    )

    assert result["ok"] is True
    assert calls == [
        ("env.control_status", {"timeout_s": 3}),
        ("env.get_env_meta", {"timeout_s": 30.0}),
        ("env.home", {"timeout_s": 120.0}),
    ]


def test_dashboard_script_exposes_confirmed_home_control():
    script = dashboard.Path(dashboard.__file__).with_name("dashboard.js").read_text()
    assert "回到初始位置" in script
    assert "window.confirm" in script
    assert "JSON.stringify({confirmed:true})" in script


@pytest.mark.parametrize(
    "session",
    [
        {"state": "succeeded", "session_state": "switch_pending"},
        {"state": "succeeded", "pending_task": {"task_id": 1}},
    ],
)
def test_home_rejects_queued_task_without_contacting_robot(session):
    def call(*args, **kwargs):
        pytest.fail("queued tasks must block homing before RPC")

    with pytest.raises(RuntimeError, match="Stop the active RPent task"):
        dashboard._home_robot(
            SimpleNamespace(call=call), SimpleNamespace(snapshot=lambda: session)
        )


@pytest.mark.parametrize(
    ("headers", "payload", "expected"),
    [
        ({}, {"confirmed": True}, 403),
        (
            {"X-RPent-Operator": "1", "Origin": "http://untrusted.invalid"},
            {"confirmed": True},
            403,
        ),
        ({"X-RPent-Operator": "1"}, {"confirmed": False}, 422),
        ({"X-RPent-Operator": "1"}, {"confirmed": True}, 200),
    ],
)
def test_home_route_requires_operator_confirmation(
    monkeypatch, tmp_path, headers, payload, expected
):
    from fastapi import FastAPI
    from fastapi.testclient import TestClient

    calls = []

    def call(method, **kwargs):
        calls.append(method)
        if method == "env.get_env_meta":
            return {"backend": "pi05_droid", "reset_moves_robot": False}
        if method == "env.control_status":
            return {"motion_enabled": True, "busy": False}
        if method == "env.home":
            return {"ok": True, "max_joint_error_rad": 0.01}
        pytest.fail(f"unexpected RPC: {method}")

    monkeypatch.setattr(
        dashboard, "make_rpc_client", lambda _: SimpleNamespace(call=call)
    )
    config = tmp_path / "robot.yaml"
    config.write_text(
        "robot: {backend: pi05_droid}\ncameras: {devices: {wrist: {serial: test}}}\n"
    )
    app = FastAPI()
    server = SimpleNamespace(
        host="127.0.0.1",
        _state=SimpleNamespace(
            snapshot=lambda: {"state": "succeeded", "session_state": "ready"}
        ),
        add_extension=lambda router, **kwargs: app.include_router(router),
    )
    dashboard.configure_dashboard(
        server,
        SimpleNamespace(robot_config=str(config), env_endpoint="http://localhost:8770"),
    )
    calls.clear()
    with TestClient(app) as client:
        response = client.post("/api/franka/home", headers=headers, json=payload)
    assert response.status_code == expected
    assert calls == (
        ["env.control_status", "env.get_env_meta", "env.home"]
        if expected == 200
        else []
    )
    if expected == 200:
        assert response.json()["max_joint_error_rad"] == 0.01
