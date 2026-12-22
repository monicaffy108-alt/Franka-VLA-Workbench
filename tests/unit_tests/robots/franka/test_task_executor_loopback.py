# Copyright 2026 The RPent Authors. Apache-2.0.
"""Offline lifecycle tests against the real C++ socket protocol (no hardware)."""

import json
import subprocess
import time
from pathlib import Path

import pytest

from pi05_control.python.bridge_client import BridgeClient, BridgeError

ROOT = Path(__file__).resolve().parents[4]
BINARY = ROOT / "build/pi05_control-robolab-mock/robolab_pi05_franka_bridge"


@pytest.fixture(params=["legacy_position", "robolab_torque"])
def bridge(tmp_path, request):
    if not BINARY.exists():
        pytest.skip("build pi05_control-robolab-mock before socket integration tests")
    config = json.loads((ROOT / "pi05_control/config/bridge.mock.json").read_text())
    config.update(teleop_controller=request.param, session_timeout_s=0.7)
    path = tmp_path / "config.json"
    path.write_text(json.dumps(config))
    client = BridgeClient(tmp_path / "bridge.sock")
    process = subprocess.Popen(
        [
            str(BINARY),
            "--mock",
            "--config",
            str(path),
            "--socket",
            str(client.socket_path),
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    try:
        until = time.monotonic() + 3
        while True:
            try:
                state = client.state()
                if state["ready"]:
                    break
            except BridgeError:
                pass
            if process.poll() is not None:
                raise AssertionError(process.stderr.read().decode())
            if time.monotonic() >= until:
                raise AssertionError("mock bridge failed to start")
            time.sleep(0.01)
        client.claim(execution_mode="tasks")
        client.heartbeat()
        cancelled = client.cancel(state_sequence=state["state_sequence"])
        # hold_ready flags and the cancelled task report are published in
        # different executor ticks; wait for the terminal report so the next
        # task is never rejected as "another task is active".
        wait_state(
            client,
            lambda s: (
                s["hold_ready"]
                and s["task"]["sequence"] == cancelled["sequence"]
                and s["task"]["status"] == "cancelled"
            ),
        )
        yield client
    finally:
        process.terminate()
        process.communicate(timeout=4)


def wait_state(client, predicate, timeout=3, *, heartbeat=True):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        state = client.state()
        if predicate(state):
            return state
        if heartbeat:
            client.heartbeat()
        time.sleep(0.02)
    raise AssertionError(f"state deadline: {state}")


def test_single_goal_finishes_without_command_resends(bridge):
    state = bridge.state()
    q = state["q"]
    q[0] += 0.02
    reply = bridge.task(
        state_sequence=state["state_sequence"],
        q_target=q,
        gripper_width=state["gripper_width"],
        joint_tolerance=0.002,
    )
    result = wait_state(
        bridge,
        lambda s: (
            s["task"]["sequence"] == reply["sequence"]
            and s["task"]["status"] == "succeeded"
        ),
    )
    assert result["last_sequence"] == reply["sequence"]
    assert result["hold_ready"]
    assert abs(result["q"][0] - q[0]) <= 0.002


def test_block_is_timed_natively_and_holds_after_last_row(bridge):
    state = bridge.state()
    start = time.monotonic()
    reply = bridge.task(
        state_sequence=state["state_sequence"], actions=[[0.2] * 7 + [0.4]] * 15
    )
    result = wait_state(
        bridge,
        lambda s: (
            s["task"]["sequence"] == reply["sequence"]
            and s["task"]["status"] == "succeeded"
        ),
    )
    assert time.monotonic() - start >= 15 / 15
    assert result["task"]["actions_executed"] == 15
    assert result["last_sequence"] == reply["sequence"]
    assert result["hold_ready"]


def test_state_reads_do_not_renew_owner_lease(bridge):
    result = wait_state(bridge, lambda s: bool(s["fault"]), heartbeat=False)
    assert "heartbeat expired" in result["fault"]
    with pytest.raises(BridgeError, match="expired"):
        bridge.heartbeat()


def test_cancel_interrupts_block_and_allows_new_task_after_hold(bridge):
    state = bridge.state()
    bridge.task(state_sequence=state["state_sequence"], actions=[[0.2] * 7 + [0.4]] * 8)
    state = wait_state(bridge, lambda s: s["task"]["actions_executed"] >= 1)
    reply = bridge.cancel(state_sequence=state["state_sequence"])
    held = wait_state(
        bridge,
        lambda s: (
            s["task"]["sequence"] == reply["sequence"]
            and s["task"]["status"] == "cancelled"
        ),
    )
    assert held["hold_ready"]
    assert held["task"]["actions_executed"] < 8
    bridge.task(
        state_sequence=held["state_sequence"],
        q_target=held["q"],
        gripper_width=held["gripper_width"],
    )
    wait_state(bridge, lambda s: s["task"]["status"] == "succeeded")


def test_invalid_chunk_does_not_consume_task_id(bridge):
    state = bridge.state()
    sequence = bridge.sequence
    with pytest.raises(BridgeError, match="1..15"):
        bridge.task(state_sequence=state["state_sequence"], actions=[[0] * 8] * 16)
    assert bridge.sequence == sequence
    assert bridge.state()["last_sequence"] == sequence


def test_heartbeat_does_not_mask_task_deadline(bridge):
    state = bridge.state()
    bridge.task(
        state_sequence=state["state_sequence"],
        actions=[[0.2] * 7 + [0.4]] * 8,
        timeout_s=0.05,
    )
    result = wait_state(bridge, lambda s: bool(s["fault"]))
    assert "task execution deadline" in result["fault"]
    assert result["task"]["status"] == "failed"


def test_policy_blocks_continue_without_gripper_stop_and_cancel_clears_reference(
    bridge,
):
    state = bridge.state()
    original_epoch = state["grip_stop_epoch"]
    for _ in range(2):
        reply = bridge.task(
            state_sequence=state["state_sequence"],
            actions=[[0.05] * 7 + [0.9]] * 2,
            policy_session=17,
            reference_lead_rad=0.02,
            policy_wait_timeout_s=2.0,
        )
        state = wait_state(
            bridge,
            lambda s: (
                s["task"]["sequence"] == reply["sequence"]
                and s["task"]["status"] == "succeeded"
            ),
        )
        assert state["task"]["policy_waiting"]
        assert state["task"]["policy_session"] == 17
        assert not state["grip_hold"]
        assert state["grip_stop_epoch"] == original_epoch
        assert (
            max(
                abs(q - r)
                for q, r in zip(state["q"], state["task"]["policy_reference"])
            )
            <= 0.021
        )
    with pytest.raises(BridgeError, match="session mismatch"):
        bridge.task(
            state_sequence=state["state_sequence"], actions=[[0] * 8], policy_session=18
        )
    state = bridge.state()
    reply = bridge.cancel(state_sequence=state["state_sequence"])
    held = wait_state(
        bridge,
        lambda s: (
            s["task"]["sequence"] == reply["sequence"]
            and s["task"]["status"] == "cancelled"
        ),
    )
    assert held["hold_ready"]
    assert not held["task"]["policy_waiting"]
    assert held["task"]["policy_session"] == 0


def test_policy_wait_times_out_despite_healthy_owner(bridge):
    state = bridge.state()
    bridge.task(
        state_sequence=state["state_sequence"],
        actions=[[0] * 8],
        policy_session=3,
        policy_wait_timeout_s=0.2,
    )
    state = wait_state(bridge, lambda s: bool(s["fault"]))
    assert state["task"]["status"] == "failed"
    with pytest.raises(BridgeError):
        bridge.task(
            state_sequence=state["state_sequence"], actions=[[0] * 8], policy_session=3
        )


@pytest.mark.parametrize(
    "setting,value",
    [
        ("reference_lead_rad", 0.051),
        ("policy_wait_timeout_s", 31),
        ("policy_session", -1),
    ],
)
def test_policy_wire_rejects_invalid_settings_before_motion(bridge, setting, value):
    state = bridge.state()
    with pytest.raises(BridgeError):
        bridge.task(
            state_sequence=state["state_sequence"],
            actions=[[0] * 8],
            **{setting: value},
        )
    assert bridge.state()["hold_ready"]


def test_native_client_policy_scope_continues_and_finishes_on_mock_bridge(
    bridge, tmp_path, monkeypatch
):
    import threading

    import numpy as np

    from robots.franka.env_client import FrankaEnvClient
    from robots.franka.native_backend import NativeBackend
    from robots.franka.native_server import NativeFacade

    config = {
        "robot": {"backend": "pi05_droid", "ip": "192.0.2.1"},
        "cameras": {"devices": {"wrist_1": {"serial": "mock", "type": "realsense"}}},
        "native_control": {
            "pi05_bridge": {
                "enabled": True,
                "mock": True,
                "config": str(tmp_path / "config.json"),
                "executable": str(BINARY),
                "socket": str(bridge.socket_path),
                "control_hz": 100,
            },
            "camera_urls": {"wrist": "http://invalid.test"},
        },
        "workspace": {"enforce_tcp_limits": False},
    }
    backend = NativeBackend(config)
    backend._enabled = True
    backend._bridge_client = bridge
    monkeypatch.setattr(backend, "_configure_command_thread", lambda: None)
    monkeypatch.setattr(backend, "get_observation", lambda: {"states": np.zeros(8)})
    backend._command_thread = threading.Thread(target=backend._command_loop)
    backend._command_thread.start()
    facade = NativeFacade(backend)

    class Rpc:
        def call(self, method, args=(), kwargs=None, **options):
            return facade._dispatch(method, args, kwargs or {})

    client = FrankaEnvClient(Rpc(), reset_on_connect=False, disarm_on_close=False)
    try:
        with client.motion_session(policy=True):
            for _ in range(2):
                actions = np.array([[0.01] * 7 + [0.9]] * 15, dtype=np.float32)
                actions[8:, :7] = -0.5
                result = client.chunk_step(actions)
                assert result["actions_predicted"] == 15
                assert result["actions_executed"] == 8
                assert result["execution"]["actions_executed"] == 8
                np.testing.assert_allclose(
                    result["execution"]["policy_requested_delta"], [0.002] * 7
                )
                trace = result["execution"]["policy_trace"]
                assert trace["sequence"] == result["execution"]["sequence"]
                assert trace["dropped_total"] == 0
                assert [step["step"] for step in trace["steps"]] == list(range(1, 9))
                for step in trace["steps"]:
                    np.testing.assert_allclose(
                        step["action"], actions[step["step"] - 1]
                    )
                    np.testing.assert_allclose(
                        np.array(step["bounded_target"]) - step["measured_q"],
                        [0.002] * 7,
                    )
                    assert step["accepted"]
                assert result["execution"]["policy_waiting"]
                assert backend._upstream_owner is not None
        assert backend._upstream_owner is None
        state = bridge.state()
        assert state["hold_ready"] and not state["task"]["policy_waiting"]
        assert backend._enabled
    finally:
        backend.stop()


@pytest.mark.parametrize("lead", [0.02, 0.05])
def test_cpp_each_row_matches_python_measured_anchor(bridge, tmp_path, lead):
    import numpy as np

    from robots.franka.droid_actions import DroidActionAdapter

    config = json.loads((tmp_path / "config.json").read_text())
    adapter = DroidActionAdapter({"reference_lead_rad": lead}, config, control_hz=100)
    rows = [[0.1] * 7 + [1], [-0.05] * 7 + [0.5], [0] * 8, [0.8] * 7 + [0]]
    state = bridge.state()
    reply = bridge.task(
        state_sequence=state["state_sequence"],
        actions=rows,
        reference_lead_rad=lead,
        policy_session=23,
    )
    state = wait_state(
        bridge,
        lambda s: (
            s["task"]["sequence"] == reply["sequence"]
            and s["task"]["status"] == "succeeded"
        ),
    )
    trace = state["task"]["policy_trace"]
    assert trace["sequence"] == reply["sequence"]
    assert trace["dropped_total"] == 0
    assert len(trace["steps"]) == len(rows)
    assert [s["timestamp_s"] for s in trace["steps"]] == sorted(
        s["timestamp_s"] for s in trace["steps"]
    )
    for step, row in zip(trace["steps"], rows):
        target, _ = adapter.targets(row, step["measured_q"])
        np.testing.assert_allclose(step["bounded_target"], target, atol=1e-12)
        np.testing.assert_allclose(
            step["raw_target"],
            np.array(step["measured_q"]) + 0.2 * np.clip(row[:7], -1, 1),
            atol=1e-12,
        )
        assert step["accepted"]
        assert not any(step["joint_limit_violation"])
        assert len(step["low_level_reference_before"]) == 7
        assert len(step["measured_dq"]) == 7
    np.testing.assert_allclose(
        trace["steps"][2]["bounded_target"], trace["steps"][2]["measured_q"]
    )
    assert all(trace["steps"][-1]["lead_limited"])
