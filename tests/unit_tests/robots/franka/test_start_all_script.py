# Copyright 2026 The RPent Authors. Apache-2.0.
"""Offline contract checks for the idempotent Franka stack launcher."""

from __future__ import annotations

import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
SCRIPT = ROOT / "robots/franka/start_all.sh"


def test_start_all_script_is_valid_bash_and_documents_safe_default():
    subprocess.run(["bash", "-n", str(SCRIPT)], check=True)
    help_text = subprocess.check_output([str(SCRIPT), "--help"], text=True)
    assert "Motion is disabled by default" in help_text
    assert "--enable-motion" in help_text
    assert "--stop" in help_text and "--status" in help_text


def test_start_all_reuses_health_and_only_replaces_recognized_components():
    script = SCRIPT.read_text()
    assert 'if "$probe"; then' in script
    assert "is already healthy; reusing it" in script
    assert "refusing to stop PID" in script
    assert "port $port is owned by unrelated PID" in script
    assert "wait_kinect_device_lock" in script
    assert "Kinect device lock is still owned" in script
    assert "exited before becoming healthy" in script
    assert "raw_camera_service.py" in script
    assert "kinect_camera_service" in script
    assert "robots.franka.native_server" in script
    assert "--dashboard-port 8771" in script


def test_start_all_preserves_explicit_motion_opt_in():
    script = SCRIPT.read_text()
    assert "ENABLE_MOTION=0" in script
    assert "if ((ENABLE_MOTION))" in script
    assert "check_realtime_limits" in script
    assert "nice=0" in script
    assert "memlock=${memlock_kb}KB is too small" in script
    assert "rtprio >= 99" in script
    assert 'rpc.call("env.set_motion_enabled"' in script


def test_start_all_rejects_incompatible_native_control_schedule():
    script = SCRIPT.read_text()
    assert 'meta.get("configured_control_cpu") != 19' in script
    assert 'meta.get("configured_command_cpu") != 13' in script
    assert 'meta.get("gil_switch_interval_s") != 0.001' in script
    assert 'contract.get("frequency_hz") != 15.0' in script
    assert 'contract.get("bridge_command_hz") is not None' in script
    assert 'contract.get("execution_owner") != "cpp_task_executor"' in script
    assert 'meta.get("task_session_version") != 1' in script


def test_task_mode_health_probe_accepts_new_contract_and_rejects_old():
    from types import SimpleNamespace
    from unittest.mock import patch

    import pytest

    from robots.franka.droid_actions import CONTRACT_ID

    script = SCRIPT.read_text()
    body = script.split("probe_env() {", 1)[1].split("\nPY\n}", 1)[0].split("\n", 2)[2]
    meta = {
        "backend": "pi05_droid",
        "robot_ip": "192.0.2.60",
        "configured_control_cpu": 19,
        "configured_command_cpu": 13,
        "gil_switch_interval_s": 0.001,
        "task_session_version": 1,
        "policy_session_version": 1,
        "session_loss_policy": "stop",
        "droid_action_contract": {
            "contract_id": CONTRACT_ID,
            "frequency_hz": 15.0,
            "execution_horizon": 8,
            "bridge_command_hz": None,
            "execution_owner": "cpp_task_executor",
            "status_poll_hz": 10.0,
            "session_heartbeat_hz": 5.0,
        },
    }
    with (
        patch(
            "rpent.utils.rpc.http_rpc.HttpRpcClient",
            return_value=SimpleNamespace(call=lambda *a, **k: meta),
        ),
        patch("sys.argv", ["-", "192.0.2.60"]),
    ):
        exec(compile(body, str(SCRIPT), "exec"), {})
        for old in (None, "droid_bounded_reference_binary_gripper_v3"):
            meta["droid_action_contract"]["contract_id"] = old
            with pytest.raises(SystemExit):
                exec(compile(body, str(SCRIPT), "exec"), {})
        meta["droid_action_contract"]["contract_id"] = CONTRACT_ID
        del meta["policy_session_version"]
        with pytest.raises(SystemExit):
            exec(compile(body, str(SCRIPT), "exec"), {})
        meta["policy_session_version"] = 1
        meta["droid_action_contract"]["execution_horizon"] = 15
        with pytest.raises(SystemExit):
            exec(compile(body, str(SCRIPT), "exec"), {})
        meta["droid_action_contract"]["execution_horizon"] = 8
        meta["droid_action_contract"]["bridge_command_hz"] = 100.0
        with pytest.raises(SystemExit):
            exec(compile(body, str(SCRIPT), "exec"), {})
    assert script.index("--check-bridge)") < script.index("ensure_component wrist 8765")


def _run_network_preparation(
    tmp_path, *, enabled=1, running=False, ready=False, sudo_ok=True, verifies=True
):
    """Execute the actual shell function with no sudo, hardware, or RPC access."""
    import shlex

    script = SCRIPT.read_text()
    function = (
        "ensure_network_priority() {"
        + script.split("ensure_network_priority() {", 1)[1].split("\n}\n", 1)[0]
        + "\n}\n"
    )
    trace = tmp_path / "trace"
    program = f"""
set -euo pipefail
ROOT='/checkout with spaces'
BRIDGE_EXECUTABLE='/custom build/bridge'
ROBOT_IP=192.0.2.60
ENABLE_MOTION={enabled}
TRACE={shlex.quote(str(trace))}
checks=0
log() {{ :; }}
fail() {{ echo "$*" >&2; exit 1; }}
motion_is_enabled() {{ echo motion >>"$TRACE"; return {0 if running else 1}; }}
check_network_priority() {{
  checks=$((checks+1)); echo check >>"$TRACE"
  if ((checks == 1)); then return {0 if ready else 1}; fi
  return {0 if verifies else 1}
}}
sudo() {{ printf 'sudo'; printf '<%s>' "$@"; printf '\\n'; return {0 if sudo_ok else 1}; }}
{function}
ensure_network_priority
echo continued
"""
    result = subprocess.run(
        ["bash", "-c", program],
        capture_output=True,
        text=True,
        stdin=subprocess.DEVNULL,
        timeout=5,
    )
    return result, trace.read_text().splitlines() if trace.exists() else []


def test_network_setup_runs_only_with_motion_opt_in(tmp_path):
    result, trace = _run_network_preparation(tmp_path, enabled=0)
    assert result.returncode == 0 and not trace
    assert "sudo" not in result.stdout


def test_enabled_bridge_is_reused_without_reconfiguring_network(tmp_path):
    result, trace = _run_network_preparation(tmp_path, running=True)
    assert result.returncode == 0 and trace == ["motion"]
    assert "sudo" not in result.stdout


def test_ready_network_does_not_request_sudo(tmp_path):
    result, trace = _run_network_preparation(tmp_path, ready=True)
    assert result.returncode == 0 and trace == ["motion", "check"]
    assert "sudo" not in result.stdout


def test_disarmed_or_missing_env_prepares_network_then_verifies(tmp_path):
    result, trace = _run_network_preparation(tmp_path)
    assert result.returncode == 0
    assert trace == ["motion", "check", "check"]
    assert (
        "sudo<-n></usr/bin/python3></checkout with spaces/robots/franka/fix_fci_network_priority.py><--robot-ip><192.0.2.60><--bridge></custom build/bridge><--apply>"
        in result.stdout
    )
    assert result.stdout.endswith("continued\n")


def test_denied_sudo_aborts_before_starting_components(tmp_path):
    result, trace = _run_network_preparation(tmp_path, sudo_ok=False)
    assert result.returncode != 0 and trace == ["motion", "check"]
    assert "continued" not in result.stdout
    assert "No new components were started" in result.stderr


def test_failed_post_setup_verification_aborts(tmp_path):
    result, trace = _run_network_preparation(tmp_path, verifies=False)
    assert result.returncode != 0 and trace == ["motion", "check", "check"]
    assert "continued" not in result.stdout
    assert "verification failed" in result.stderr
