# Copyright 2026 The RPent Authors.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Exercise daemon socket startup using mock hardware only."""

from __future__ import annotations

import json
import signal
import socket
import subprocess
import tempfile
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
BINARY = ROOT / "build/dual_franka_gello/dual_franka_arm_daemon"
CONFIG = ROOT / "standalone/dual_franka_gello/config/arm.example.json"
pytestmark = pytest.mark.skipif(
    not BINARY.exists(), reason="build the arm daemon first"
)


@pytest.fixture
def endpoint():
    with tempfile.TemporaryDirectory(prefix="dfg-socket-") as directory:
        yield Path(directory) / "arm.sock"


def command(endpoint: Path) -> list[str]:
    return [str(BINARY), "--config", str(CONFIG), "--socket", str(endpoint), "--mock"]


def request(endpoint: Path, payload: dict) -> dict:
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
        client.settimeout(0.2)
        client.connect(str(endpoint))
        client.sendall((json.dumps(payload) + "\n").encode())
        wire = b""
        while b"\n" not in wire:
            chunk = client.recv(65536)
            if not chunk:
                raise RuntimeError("daemon closed socket")
            wire += chunk
    return json.loads(wire.split(b"\n", 1)[0])


def state(endpoint: Path) -> dict:
    return request(endpoint, {"op": "state", "protocol": 1})


def start(endpoint: Path) -> subprocess.Popen:
    process = subprocess.Popen(
        command(endpoint), stdout=subprocess.PIPE, stderr=subprocess.PIPE
    )
    try:
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            if process.poll() is not None:
                raise AssertionError(process.communicate())
            try:
                if state(endpoint).get("ready"):
                    return process
            except (OSError, RuntimeError):
                pass
            time.sleep(0.01)
        raise AssertionError("mock daemon startup timed out")
    except BaseException:
        stop(process)
        raise


def stop(process: subprocess.Popen) -> None:
    if process.poll() is None:
        process.send_signal(signal.SIGTERM)
    try:
        process.communicate(timeout=5)
    except subprocess.TimeoutExpired:
        process.kill()
        process.communicate(timeout=5)
        raise


def test_restart_after_killed_daemon_reclaims_stale_socket(endpoint):
    first = start(endpoint)
    first.kill()
    first.communicate(timeout=5)
    assert endpoint.is_socket()
    second = start(endpoint)
    try:
        assert state(endpoint)["mock"] is True
    finally:
        stop(second)
    assert not endpoint.exists()


def test_second_daemon_preserves_running_daemon(endpoint):
    first = start(endpoint)
    try:
        original_session = state(endpoint)["session"]
        result = subprocess.run(
            command(endpoint), capture_output=True, text=True, timeout=5
        )
        assert result.returncode != 0
        assert "already owned by another daemon" in result.stderr
        assert state(endpoint)["session"] == original_session
    finally:
        stop(first)


@pytest.mark.parametrize("listening", [False, True])
@pytest.mark.parametrize("alias", [False, True])
def test_existing_socket_without_lock_is_preserved(endpoint, listening, alias):
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as existing:
        existing.bind(
            f"{endpoint.parent}/./{endpoint.name}" if alias else str(endpoint)
        )
        if listening:
            existing.listen(1)
        inode = endpoint.stat().st_ino
        result = subprocess.run(
            command(endpoint), capture_output=True, text=True, timeout=5
        )
        assert result.returncode != 0
        assert "Address already in use" in result.stderr
        assert endpoint.stat().st_ino == inode


def test_regular_file_is_not_removed(endpoint):
    endpoint.write_text("preserve me")
    result = subprocess.run(
        command(endpoint), capture_output=True, text=True, timeout=5
    )
    assert result.returncode != 0
    assert endpoint.read_text() == "preserve me"


def test_missing_directory_reports_os_error_before_hardware_access(endpoint):
    args = command(endpoint / "missing.sock")
    # Invalid host must never be contacted: local socket setup should fail first.
    args[-1:] = ["--robot", "invalid.invalid"]
    result = subprocess.run(args, capture_output=True, text=True, timeout=5)
    assert result.returncode != 0
    assert "No such file or directory" in result.stderr
    assert "libfranka" not in result.stderr


def test_home_profile_freezes_hand_and_rejects_unknown_profile(endpoint):
    from dual_franka_gello.client import ArmClient, ArmClientError

    process = start(endpoint)
    client = ArmClient(endpoint)
    try:
        initial = client.claim()
        assert initial["home_profile_version"] == 1
        goal = initial["q"].copy()
        goal[0] += 0.02
        for pair in range(1, 7):
            current = client.state()
            client.command(
                goal,
                0.0,
                state_sequence=current["state_sequence"],
                pair_sequence=pair,
                motion_profile="home",
            )
            time.sleep(0.02)
        current = client.state()
        assert current["gripper_width"] == pytest.approx(initial["gripper_width"])
        assert current["q_reference"][0] > initial["q_reference"][0]
        with pytest.raises(ArmClientError, match="unknown motion profile"):
            client.command(
                goal,
                0.0,
                state_sequence=current["state_sequence"],
                pair_sequence=7,
                motion_profile="typo",
            )
    finally:
        client.stop()
        stop(process)


def test_protocol_rejects_malformed_targets_and_track_to_home(endpoint):
    process = start(endpoint)
    try:
        feedback = state(endpoint)
        owner = {
            "protocol": 1,
            "session": feedback["session"],
            "controller_id": "offline-protocol-test",
        }
        assert request(endpoint, {**owner, "op": "claim"})["ok"]

        def send(**overrides):
            latest = state(endpoint)
            return request(
                endpoint,
                {
                    **owner,
                    "op": "command",
                    "sequence": 1,
                    "pair_sequence": 1,
                    "state_sequence": latest["state_sequence"],
                    "q_target": latest["q"],
                    "gripper_width": 0.08,
                    **overrides,
                },
            )

        for field in ("sequence", "pair_sequence", "state_sequence"):
            for value in (-1, 1.5, True):
                reply = send(**{field: value})
                assert not reply["ok"]
                assert "unsigned integers" in reply["error"]
        reply = send(q_target=[*feedback["q"], 0.0])
        assert not reply["ok"] and "seven elements" in reply["error"]
        assert send()["ok"]
        reply = send(sequence=2, pair_sequence=2, motion_profile="home")
        assert not reply["ok"]
        assert "completed hold first" in reply["error"]
    finally:
        stop(process)


@pytest.mark.parametrize("future", [False, True])
def test_rejected_hold_identifies_endpoint_and_stale_state_reason(endpoint, future):
    from dual_franka_gello.client import ArmClient, ArmClientError

    process = start(endpoint)
    client = ArmClient(endpoint)
    try:
        feedback = client.claim()
        if future:
            referenced = feedback["state_sequence"] + 1000000
        else:
            referenced = feedback["state_sequence"]
            deadline = time.monotonic() + 2
            while state(endpoint)["state_sequence"] - referenced <= 60:
                assert time.monotonic() < deadline
                time.sleep(0.01)
        with pytest.raises(ArmClientError) as caught:
            client.hold(state_sequence=referenced, pair_sequence=1)
        error = str(caught.value)
        assert str(endpoint) in error and "op=hold" in error
        assert f"future={int(future)}" in error
        assert f"sequence_lag_exceeded={int(not future)}" in error
        assert f"requested_state={referenced}" in error
        assert "state_age_s=" in error
        assert '"control_command_success_rate"' in error
        # A rejected heartbeat must not arm the follower or consume its sequence.
        current = client.state()
        assert current["armed"] is False
        assert current["last_sequence"] == client.sequence == 0
    finally:
        client.stop()
        stop(process)


@pytest.mark.parametrize("speed", ["0", "-1", "nan", "inf", "0.08oops"])
def test_daemon_rejects_invalid_hand_speed_before_binding(endpoint, speed):
    result = subprocess.run(
        [*command(endpoint), "--hand-speed", speed],
        capture_output=True,
        text=True,
        timeout=5,
    )
    assert result.returncode != 0
    assert "--hand-speed must be finite and positive" in result.stderr
    assert not endpoint.exists()


def test_daemon_speed_override_is_reported_without_mutating_config(endpoint):
    original = CONFIG.read_bytes()
    process = subprocess.Popen(
        [*command(endpoint), "--hand-speed", "0.06"],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    try:
        deadline = time.monotonic() + 5
        while not endpoint.exists():
            assert process.poll() is None
            assert time.monotonic() < deadline
            time.sleep(0.01)
        # This test only starts a mock; speed affects the real driver in C++ tests.
        assert state(endpoint)["ok"]
    finally:
        process.send_signal(signal.SIGTERM)
        stdout, stderr = process.communicate(timeout=5)
    assert process.returncode == 0, stderr
    assert b"speed_m_s=0.06" in stderr
    assert CONFIG.read_bytes() == original
    assert not endpoint.exists()


def test_normal_exit_preserves_control_summary(endpoint):
    process = start(endpoint)
    try:
        initial = state(endpoint)
        process.send_signal(signal.SIGTERM)
        _, stderr = process.communicate(timeout=5)
        prefix = "control session summary: "
        lines = [
            line for line in stderr.decode().splitlines() if line.startswith(prefix)
        ]
        assert process.returncode == 0
        assert len(lines) == 1
        summary = json.loads(lines[0][len(prefix) :])
        assert summary["mock"] is True
        assert summary["fault_code"] == 0
        assert summary["callback_count"] >= initial["callback_count"] > 0
        assert summary["control_exception_mono_s"] == 0
        assert "max_host_callback_gap_s" in summary
        assert "max_callback_work_s" in summary
    finally:
        stop(process)


def test_mock_pair_returns_then_opens_before_exit(endpoint):
    import numpy as np
    from dual_franka_gello.client import ArmClient
    from dual_franka_gello.coordinator import (
        CoordinatorConfig,
        DualTeleopCoordinator,
        TeleopMode,
    )

    from standalone.dual_franka_gello.tests.test_coordinator import FakeLeader

    other = endpoint.with_name("right.sock")
    processes = [start(endpoint)]
    coordinator = None
    try:
        processes.append(start(other))
        clients = [ArmClient(path) for path in (endpoint, other)]
        homes = tuple(client.state()["q"] for client in clients)
        leaders = [FakeLeader(np.r_[q, 0.75]) for q in homes]
        coordinator = DualTeleopCoordinator(
            *clients, *leaders, CoordinatorConfig(), home_targets=homes
        )
        coordinator.connect()
        coordinator.request_home()
        deadline = time.monotonic() + 6
        while not coordinator.home_once():
            assert time.monotonic() < deadline
            time.sleep(0.01)
        assert coordinator.startup_home_complete
        coordinator.enable()
        assert coordinator.mode is TeleopMode.ACTIVE
        for _ in range(75):
            coordinator.command_once()
            time.sleep(0.01)
        assert all(client.state()["gripper_width"] < 0.04 for client in clients)
        coordinator.request_exit()
        deadline = time.monotonic() + 6
        while not coordinator.home_once():
            assert time.monotonic() < deadline
            assert all(process.poll() is None for process in processes)
            time.sleep(0.01)
        assert coordinator.mode is TeleopMode.STOPPED
        assert all(s["gripper_width"] >= 0.079 for s in coordinator.states)
    finally:
        if coordinator is not None:
            coordinator.close()
        for process in processes:
            stop(process)
