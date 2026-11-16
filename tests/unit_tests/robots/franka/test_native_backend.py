# Copyright 2026 The RPent Authors. Apache-2.0.
"""Direct pi0.5-DROID ENV, motion gating, and operator-stop regressions."""

import base64
import io
import json
import threading
from pathlib import Path

import numpy as np
import pytest
from PIL import Image

from robots.franka.native_backend import NativeBackend
from robots.franka.native_server import NativeFacade
from rpent.dashboard.state import _parse_task


def _png() -> bytes:
    buffer = io.BytesIO()
    Image.new("RGB", (1, 1), (1, 2, 3)).save(buffer, format="PNG")
    return buffer.getvalue()


def _camera(serial: str, depth_mm: int = 500) -> dict:
    depth_buffer = io.BytesIO()
    Image.fromarray(np.full((1, 1), depth_mm, dtype=np.uint16)).save(
        depth_buffer, format="PNG"
    )
    return {
        "serial": serial,
        "K": [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
        "width": 1,
        "height": 1,
        "distortion_model": "none",
        "distortion": [],
        "depth_aligned_to_color": True,
        "depth_scale": 0.001,
        "depth_png_b64": base64.b64encode(depth_buffer.getvalue()).decode(),
    }


def _config(tmp_path: Path, *, mock: bool = True) -> dict:
    tmp_path.mkdir(parents=True, exist_ok=True)
    bridge_config = tmp_path / "bridge.json"
    bridge_config.write_text(
        json.dumps(
            {
                "hardware_verified": False,
                "joint_delta_scale": [0.03] * 7,
                "max_velocity": [0.3] * 4 + [0.4] * 3,
                "joint_lower": [-1.0] * 7,
                "joint_upper": [1.0] * 7,
                "gripper_max_width": 0.085,
                "load_mass": None,
                "load_center": None,
                "load_inertia": None,
                "gripper_device": None,
                "robotiq_open_position": None,
                "robotiq_closed_position": None,
            }
        )
    )
    return {
        "robot": {"backend": "pi05_droid", "ip": "172.16.0.30"},
        "cameras": {
            "devices": {
                "wrist_1": {"serial": "wrist", "type": "realsense"},
                "external_1": {"serial": "external", "type": "kinect2"},
            }
        },
        "native_control": {
            "pi05_bridge": {
                "enabled": True,
                "mock": mock,
                "config": str(bridge_config),
                "executable": "/tmp/pi05_franka_bridge",
                "socket": str(tmp_path / "bridge.sock"),
                "control_hz": 15.0,
            },
            "camera_urls": {
                "external": "http://127.0.0.1:8766/raw/base",
                "wrist": "http://127.0.0.1:8765/raw/wrist",
            },
        },
        "workspace": {
            "ee_pose_limit_min": [0.36, -0.1, 0.12, 2.87, -0.21, -0.32],
            "ee_pose_limit_max": [0.55, 0.1, 0.35, 3.37, 0.3, 0.18],
        },
    }


@pytest.fixture
def backend(tmp_path):
    return NativeBackend(_config(tmp_path))


def _bridge_state(q=None, width=0.085):
    return {
        "ok": True,
        "ready": True,
        "stopped": False,
        "fault": "",
        "q": list(q or [0.0] * 7),
        "dq": [0.0] * 7,
        "O_T_EE": np.eye(4).flatten(order="F").tolist(),
        "O_J_EE": np.pad(np.eye(6), ((0, 0), (0, 1))).flatten(order="F").tolist(),
        "gripper_width": width,
        "state_sequence": 11,
        "state_age_s": 0.001,
        "gripper_age_s": 0.005,
        "stopping": False,
    }


def test_default_disarmed_and_operator_can_enable(backend, tmp_path, monkeypatch):
    started = []
    monkeypatch.setattr(backend, "_start_bridge", lambda: started.append(True))
    assert backend.get_env_meta()["reset_moves_robot"] is False
    backend.set_motion_enabled(True)
    assert started == [True]
    disarmed = NativeBackend(_config(tmp_path / "disarmed"))
    with pytest.raises(RuntimeError, match="cancelled"):
        disarmed.chunk_step(np.zeros((1, 8), dtype=np.float32))


def test_stop_bypasses_rpc_motion_lock(backend, monkeypatch):
    monkeypatch.setattr(backend, "stop", lambda: {"motion_enabled": False})
    facade = NativeFacade(backend)
    with facade._dispatch_lock.write():
        result = facade._dispatch("env.stop", (), {})
    assert result["motion_enabled"] is False


def test_reset_is_observation_only(backend, monkeypatch):
    monkeypatch.setattr(backend, "stop", lambda: {})
    monkeypatch.setattr(backend, "get_robot_state", lambda: {"observed": True})
    result = backend.reset()
    assert result["robot_state"] == {"observed": True}
    assert result["info"]["reset_moves_robot"] is False


def test_state_frame_and_gripper_match_bridge_contract(backend, monkeypatch):
    matrix = np.diag([1.0, -1.0, -1.0, 1.0])
    matrix[:3, 3] = [0.45, 0, 0.3]
    state = _bridge_state(width=0.02125)
    state["O_T_EE"] = matrix.flatten(order="F").tolist()
    monkeypatch.setattr(backend, "_runtime_state", lambda: state)

    raw = backend.get_robot_state()["raw_base_state"]

    assert np.allclose(raw["tcp_pose"][:3], [0.45, 0, 0.3])
    assert np.allclose(np.abs(raw["tcp_pose"][3:]), [1, 0, 0, 0])
    assert raw["driver_state"]["gripper_position"] == pytest.approx(0.75)


def test_camera_metadata_preserves_mixed_native_camera_types(backend, monkeypatch):
    monkeypatch.setattr(
        backend,
        "camera_frame",
        lambda role: (
            b"png",
            {
                "serial": "external" if role == "external" else "wrist",
                "K": [[1, 0, 2], [0, 1, 3], [0, 0, 1]],
                "width": 640,
                "height": 480,
                "distortion_model": "none",
                "distortion": [],
            },
        ),
    )

    metadata = backend.get_camera_meta()

    assert metadata["observation_camera_map"] == {
        "main": "external_1",
        "wrist": "wrist_1",
    }
    assert metadata["cameras"]["external_1"]["camera_type"] == "kinect2"
    assert metadata["cameras"]["wrist_1"]["camera_type"] == "realsense"


def test_instruction_tail_preserves_full_command():
    from robots.franka.robot_spec import FRANKA_DASHBOARD_SPEC

    spec = FRANKA_DASHBOARD_SPEC["task"]
    assert _parse_task(spec, "/rpent-task 0 观察 棋盘 先不要移动") == {
        "task_id": 0,
        "instruction": "观察 棋盘 先不要移动",
    }


def test_pi05_bridge_command_uses_direct_binary_and_site_config(backend, tmp_path):
    assert backend._bridge_command() == [
        "/tmp/pi05_franka_bridge",
        "--config",
        str(tmp_path / "bridge.json"),
        "--socket",
        str(tmp_path / "bridge.sock"),
        "--mock",
    ]
    assert backend.get_env_meta()["action_dim"] == 8
    assert backend.get_env_meta()["capabilities"] == [
        "observe",
        "move_delta",
        "rotate_delta",
        "set_gripper",
        "chunk_step",
    ]


def test_real_bridge_rejects_unverified_hardware_before_spawn(tmp_path, monkeypatch):
    backend = NativeBackend(_config(tmp_path, mock=False))
    backend._bridge_executable = tmp_path / "pi05_franka_bridge"
    backend._bridge_executable.touch()
    monkeypatch.setattr(
        "robots.franka.native_backend.subprocess.Popen",
        lambda *args, **kwargs: pytest.fail("must reject before spawning"),
    )
    with pytest.raises(ValueError, match="not verified"):
        backend._start_bridge()


def test_chunk_updates_absolute_target_and_droid_gripper_width(backend, monkeypatch):
    backend._enabled = True
    states = iter(
        [
            _bridge_state([0.1] * 7),
            _bridge_state([0.2] * 7),
        ]
    )
    monkeypatch.setattr(backend, "_bridge_runtime_state", lambda: next(states))
    monkeypatch.setattr(backend, "get_observation", lambda: {"states": np.zeros(8)})
    monkeypatch.setattr("robots.franka.native_backend.time.sleep", lambda _: None)

    result = backend.chunk_step(
        np.asarray([[1.0] * 7 + [1.0], [-1.0] * 7 + [0.0]], dtype=np.float32)
    )

    assert np.allclose(
        backend._target_q,
        np.asarray([0.2] * 7) - np.asarray([0.3] * 4 + [0.4] * 3) / 15,
    )
    assert backend._target_width == pytest.approx(0.085)
    assert result["actions_executed"] == 2


def test_observation_uses_external_and_wrist_and_normalizes_gripper(
    backend, monkeypatch
):
    monkeypatch.setattr(backend, "camera_frame", lambda role: (_png(), _camera(role)))
    monkeypatch.setattr(
        backend,
        "_runtime_state",
        lambda: _bridge_state([0.25] * 7, width=0.02125),
    )

    observation = backend.get_observation()

    assert observation["main_images"].shape == (1, 1, 3)
    assert observation["main_depths"].shape == (1, 1)
    assert observation["main_depths"][0, 0] == pytest.approx(0.5)
    assert observation["wrist_images"].shape == (1, 1, 3)
    assert observation["wrist_depths"][0, 0] == pytest.approx(0.5)
    assert np.allclose(observation["states"][:7], [0.25] * 7)
    assert observation["states"][7] == pytest.approx(0.75)


def test_depth_decoder_rejects_unaligned_or_wrong_shape():
    camera = _camera("wrist")
    camera["depth_aligned_to_color"] = False
    with pytest.raises(ValueError, match="not aligned"):
        NativeBackend._decode_depth_m(camera)

    camera = _camera("wrist")
    camera["width"] = 2
    with pytest.raises(ValueError, match="shape mismatch"):
        NativeBackend._decode_depth_m(camera)


def test_command_loop_is_the_only_bridge_command_owner(backend):
    calls = []

    backend._tracking_requested = True

    class Client:
        def state(self):
            state = _bridge_state()
            state.update(hold_ready=True, applied_sequence=1)
            return state

        def hold(self, **kwargs):
            calls.append((threading.current_thread().name, {"hold": True, **kwargs}))
            return {"sequence": 1}

        def command(self, **kwargs):
            calls.append((threading.current_thread().name, kwargs))
            backend._command_stop.set()
            return {"ok": True, "sequence": 2}

    backend._bridge_client = Client()
    backend._command_loop()

    assert len(calls) == 2
    assert calls[0][1]["hold"] is True
    assert calls[1][0] == "MainThread"
    assert calls[1][1]["state_sequence"] == 11


def test_stop_sends_irreversible_bridge_stop_and_reaps_process(backend):
    stopped = []

    class Client:
        def stop(self):
            stopped.append(True)

    class Process:
        returncode = None

        def poll(self):
            return self.returncode

        def terminate(self):
            self.returncode = 0

        def wait(self, timeout=None):
            return self.returncode

    backend._enabled = True
    backend._bridge_client = Client()
    backend._bridge_process = Process()

    status = backend.stop()

    assert stopped == [True]
    assert status["motion_enabled"] is False
    assert status["pi05_bridge"]["running"] is False
    assert backend._bridge_process is None


def test_stop_removes_socket_owned_by_reaped_bridge(backend):
    socket_path = backend._socket_path
    socket_path.touch()

    class Client:
        def stop(self):
            return {"ok": True}

    class Process:
        returncode = None

        def poll(self):
            return self.returncode

        def terminate(self):
            self.returncode = 0

        def wait(self, timeout=None):
            return self.returncode

    backend._bridge_socket_owned = True
    backend._bridge_client = Client()
    backend._bridge_process = Process()

    backend.stop()

    assert not socket_path.exists()
    assert backend._bridge_socket_owned is False


def test_command_loop_fault_reaps_bridge_and_removes_owned_socket(backend):
    socket_path = backend._socket_path
    socket_path.touch()

    class Client:
        def state(self):
            state = _bridge_state()
            state["fault"] = "communication_constraints_violation"
            return state

        def stop(self):
            return {"ok": True}

    class Process:
        returncode = None

        def poll(self):
            return self.returncode

        def terminate(self):
            self.returncode = 0

        def wait(self, timeout=None):
            return self.returncode

    backend._enabled = True
    backend._bridge_socket_owned = True
    backend._bridge_client = Client()
    backend._bridge_process = Process()
    backend._command_thread = threading.current_thread()

    backend._command_loop()

    assert (
        backend._bridge_error
        == "pi0.5 bridge unavailable: communication_constraints_violation"
    )
    assert backend._bridge_process is None
    assert backend._bridge_client is None
    assert not socket_path.exists()


def test_startup_failure_removes_socket_created_by_bridge(backend, monkeypatch):
    socket_path = backend._socket_path

    class Process:
        returncode = None

        def poll(self):
            return self.returncode

        def terminate(self):
            self.returncode = 0

        def wait(self, timeout=None):
            return self.returncode

    class Client:
        def __init__(self, *args, **kwargs):
            socket_path.touch()

        def state(self):
            return {"fault": "FCI refused"}

    backend._bridge_executable = backend._socket_path.parent / "bridge"
    backend._bridge_executable.write_text("")
    monkeypatch.setattr(
        "robots.franka.native_backend.subprocess.Popen", lambda *a, **k: Process()
    )
    monkeypatch.setattr("robots.franka.native_backend.BridgeClient", Client)
    monkeypatch.setattr("robots.franka.native_backend.time.sleep", lambda _: None)
    backend._startup_timeout_s = 0.001

    with pytest.raises(RuntimeError, match="pi0.5 bridge fault: FCI refused"):
        backend._start_bridge()

    assert not socket_path.exists()
    assert backend._bridge_socket_owned is False


def test_chunk_rejects_overlap_and_stops_after_disarm(backend, monkeypatch):
    backend._enabled = True
    backend._chunk_active = True
    with pytest.raises(ValueError, match="already running"):
        backend.chunk_step(np.zeros((1, 8), dtype=np.float32))

    backend._chunk_active = False

    def state_then_disarm():
        backend._enabled = False
        return _bridge_state()

    monkeypatch.setattr(backend, "_bridge_runtime_state", state_then_disarm)
    monkeypatch.setattr(backend, "stop", lambda: {})
    with pytest.raises(RuntimeError, match="cancelled"):
        backend.chunk_step(np.zeros((2, 8), dtype=np.float32))


def test_rpent_motion_tools_share_the_pi05_bridge_target(backend, monkeypatch):
    state = _bridge_state()
    pose = np.diag([1.0, -1.0, -1.0, 1.0])
    pose[:3, 3] = [0.45, 0.0, 0.2]
    state["O_T_EE"] = pose.flatten(order="F").tolist()
    backend._enabled = True
    monkeypatch.setattr(backend, "_bridge_runtime_state", lambda: state)
    monkeypatch.setattr(backend, "_servo_pose", lambda target: {"iterations": 1})
    monkeypatch.setattr(
        backend, "_wait_gripper", lambda width: {"gripper_error_m": 0.0}
    )

    moved = backend.move_delta([0.01, 0.0, 0.0])
    rotated = backend.rotate_delta([0.0, 0.0, 0.05])
    closed = backend.set_gripper(open=False)

    assert moved["execution"] == "pi05_franka_bridge"
    assert rotated["execution"] == "pi05_franka_bridge"
    assert closed["execution"] == "pi05_franka_bridge"
    with backend._target_lock:
        assert backend._target_width == 0.0
        assert backend._target_q.shape == (7,)


def test_command_loop_remains_held_without_a_tool_target(backend):
    calls = []

    class Client:
        def state(self):
            state = _bridge_state()
            state.update(hold_ready=True, applied_sequence=1)
            return state

        def hold(self, **kwargs):
            calls.append(kwargs)
            if len(calls) == 2:
                backend._command_stop.set()
            return {"sequence": len(calls)}

        def command(self, **kwargs):
            pytest.fail("no tracking command without a tool target")

    backend._bridge_client = Client()
    backend._command_loop()
    assert len(calls) == 2
    assert backend._bridge_error is None


def test_tracking_waits_for_first_hold_ack_and_gripper_stop(backend):
    backend._tracking_requested = True
    calls = []
    statuses = iter([(False, 0), (True, 0), (False, 1), (True, 1)])

    class Client:
        def state(self):
            state = _bridge_state()
            ready, applied = next(statuses)
            state.update(hold_ready=ready, applied_sequence=applied)
            return state

        def hold(self, **kwargs):
            calls.append("hold")
            return {"sequence": len(calls)}

        def command(self, **kwargs):
            calls.append("command")
            backend._command_stop.set()
            return {"ok": True, "sequence": 4}

    backend._bridge_client = Client()
    backend._command_loop()
    assert calls == ["hold", "hold", "hold", "command"]
    assert backend._bridge_error is None


def _verified_calibration(backend):
    backend._bridge_mock = False
    backend._bridge_calibration.update(
        hardware_verified=True,
        load_mass=0.0,
        load_center=[0.0] * 3,
        load_inertia=[0.0] * 9,
        gripper_device="/dev/test-only",
        robotiq_open_position=0,
        robotiq_closed_position=255,
        expected_desk_tool={
            "mass": 0.9,
            "centerOfMass": [0.0] * 3,
            "inertia": (np.eye(3) * 0.001).ravel().tolist(),
            "transformation": np.eye(4).ravel(order="F").tolist(),
        },
    )


def test_verified_desk_profile_passes_without_connecting(backend):
    _verified_calibration(backend)
    backend._validate_hardware_config()


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("mass", float("nan")),
        ("mass", 0),
        ("centerOfMass", [0, 0]),
        ("inertia", [float("inf")] * 9),
        ("transformation", [0] * 16),
    ],
)
def test_invalid_desk_profile_rejected_before_start(backend, field, value):
    _verified_calibration(backend)
    backend._bridge_calibration["expected_desk_tool"][field] = value
    with pytest.raises(ValueError, match="expected_desk_tool"):
        backend._validate_hardware_config()


def test_control_cpu_reaches_original_robolab_thread_helper(tmp_path, monkeypatch):
    import os

    cpu = min(os.sched_getaffinity(0))
    config = _config(tmp_path)
    config["native_control"]["cpu"] = cpu
    config["native_control"]["pi05_bridge"]["socket"] = str(tmp_path / "test.sock")
    config["native_control"]["pi05_bridge"]["log_dir"] = str(tmp_path / "logs")
    backend = NativeBackend(config)
    backend._bridge_executable = tmp_path / "mock-bridge"
    backend._bridge_executable.touch()
    monkeypatch.setenv("RPENT_TEST_INHERITED", "kept")
    monkeypatch.delenv("PI05_CONTROL_CPU", raising=False)
    spawned = []

    class Process:
        returncode = None

        def poll(self):
            return self.returncode

        def terminate(self):
            self.returncode = 0

        def wait(self, timeout=None):
            return self.returncode

    class Client:
        def __init__(self, *args, **kwargs):
            pass

        def state(self):
            return _bridge_state()

        def claim(self):
            return {}

        def stop(self):
            return {}

    def spawn(command, **kwargs):
        spawned.append((command, kwargs))
        return Process()

    monkeypatch.setattr("robots.franka.native_backend.subprocess.Popen", spawn)
    monkeypatch.setattr("robots.franka.native_backend.BridgeClient", Client)
    monkeypatch.setattr(backend, "_command_loop", lambda: None)
    try:
        backend._start_bridge()
        child_env = spawned[0][1]["env"]
        assert child_env["PI05_CONTROL_CPU"] == str(cpu)
        assert child_env["RPENT_TEST_INHERITED"] == "kept"
        assert "PI05_CONTROL_CPU" not in os.environ
        assert backend.control_status()["configured_control_cpu"] == cpu
        command, options = spawned[0]
        assert options["stdout"].name == str(backend._bridge_log_path)
        assert backend._bridge_log_path.is_file()
        assert command[command.index("--fault-log") + 1] == str(backend._fault_log_path)
        assert backend._bridge_log_path.parent.stat().st_mode & 0o077 == 0
    finally:
        backend.stop()


def test_invalid_cpu_affinity_is_rejected_before_spawn(tmp_path, monkeypatch):
    config = _config(tmp_path)
    config["native_control"]["cpu"] = 2
    config["native_control"]["pi05_bridge"]["socket"] = str(tmp_path / "test.sock")
    backend = NativeBackend(config)
    backend._bridge_executable = tmp_path / "mock-bridge"
    backend._bridge_executable.touch()
    monkeypatch.setattr(
        "robots.franka.native_backend.os.sched_getaffinity", lambda _: {0, 1}
    )
    monkeypatch.setattr(
        "robots.franka.native_backend.subprocess.Popen",
        lambda *a, **k: pytest.fail("must not spawn"),
    )
    with pytest.raises(ValueError, match="outside this process CPU affinity"):
        backend._start_bridge()


@pytest.mark.parametrize("cpu", [True, -1, 1.5, "10"])
def test_cpu_parameter_is_not_coerced(tmp_path, cpu):
    config = _config(tmp_path)
    config["native_control"]["cpu"] = cpu
    with pytest.raises(ValueError, match="non-negative integer"):
        NativeBackend(config)


def test_real_bridge_command_forwards_only_runtime_ip(tmp_path):
    config = _config(tmp_path, mock=False)
    config["robot"]["ip"] = "192.0.2.41"
    backend = NativeBackend(config)
    command = backend._bridge_command()
    assert command[command.index("--robot") + 1] == "192.0.2.41"
    assert "--mock" not in command
    assert backend.get_env_meta()["robot_ip"] == "192.0.2.41"


@pytest.mark.parametrize("roll", [3.136, -3.136, 3.30])
def test_workspace_accepts_equivalent_roll_across_pi(backend, roll):
    from scipy.spatial.transform import Rotation

    target = np.eye(4)
    target[:3, 3] = [0.45, 0, 0.2]
    target[:3, :3] = Rotation.from_euler("xyz", [roll, 0, 0]).as_matrix()
    backend._check_workspace_target(target)


@pytest.mark.parametrize(
    "angles", [[2.8, 0, 0], [-2.8, 0, 0], [3.14, 0.4, 0], [3.14, 0, 0.5]]
)
def test_workspace_wrapping_does_not_expand_rotation_bounds(backend, angles):
    from scipy.spatial.transform import Rotation

    target = np.eye(4)
    target[:3, 3] = [0.45, 0, 0.2]
    target[:3, :3] = Rotation.from_euler("xyz", angles).as_matrix()
    with pytest.raises(ValueError, match="exceeds configured workspace"):
        backend._check_workspace_target(target)


def test_workspace_wrapping_does_not_expand_translation_bounds(backend):
    from scipy.spatial.transform import Rotation

    target = np.eye(4)
    target[:3, 3] = [0.35, 0, 0.2]
    target[:3, :3] = Rotation.from_euler("xyz", [-3.136, 0, 0]).as_matrix()
    with pytest.raises(ValueError, match="exceeds configured workspace"):
        backend._check_workspace_target(target)


def test_concurrent_stop_releases_bridge_once(backend):
    import time
    from concurrent.futures import ThreadPoolExecutor

    calls = []

    class Client:
        def stop(self):
            calls.append("stop")
            time.sleep(0.03)

    class Process:
        returncode = None

        def poll(self):
            return self.returncode

        def terminate(self):
            calls.append("terminate")
            self.returncode = 0

        def wait(self, timeout=None):
            return self.returncode

    backend._enabled = True
    backend._bridge_client = Client()
    backend._bridge_process = Process()
    barrier = threading.Barrier(2)

    def stop():
        barrier.wait(timeout=1)
        return backend.stop()

    with ThreadPoolExecutor(max_workers=2) as pool:
        futures = [pool.submit(stop) for _ in range(2)]
        results = [future.result(timeout=3) for future in futures]
    assert calls == ["stop", "terminate"]
    assert all(not result["motion_enabled"] for result in results)
    assert all(not result["pi05_bridge"]["running"] for result in results)


def test_stop_joins_command_owner_before_stop_transaction(backend):
    events = []

    class CommandThread:
        def join(self, timeout):
            events.append("joined")

    class Client:
        def stop(self):
            assert events == ["joined"]
            events.append("stop")

    backend._command_thread = CommandThread()
    backend._bridge_client = Client()
    backend.stop()
    assert events == ["joined", "stop"]


def test_tracking_audit_preserves_actual_absolute_joint_target(backend):
    target = [0.002, -0.003, 0.004, -0.005, 0.006, -0.007, 0.008]
    backend._target_q = np.asarray(target)
    backend._target_width = 0.08
    backend._tracking_requested = True

    class Client:
        def state(self):
            result = _bridge_state([0.001] * 7)
            result.update(hold_ready=True, applied_sequence=1)
            return result

        def hold(self, **kwargs):
            return {"sequence": 1}

        def command(self, **kwargs):
            assert kwargs["q_target"] == target
            backend._command_stop.set()
            return {"ok": True, "sequence": 2}

    backend._bridge_client = Client()
    backend._command_loop()
    audit = backend.control_status()["pi05_bridge"]["last_command"]
    assert audit["q_target"] == target
    assert audit["measured_q"] == [0.001] * 7
    assert audit["gripper_width_target"] == 0.08
    assert audit["bridge_reply"]["sequence"] == 2


def test_stream_control_owns_motion_and_bounds_cartesian_target(backend, monkeypatch):
    state = _bridge_state()
    pose = np.eye(4)
    pose[:3, :3] = np.diag([1.0, -1.0, -1.0])
    pose[:3, 3] = [0.45, 0.0, 0.2]
    state["O_T_EE"] = pose.flatten(order="F").tolist()
    backend._enabled = True
    backend._chunk_active = True
    backend._stream_owner = "quest"
    monkeypatch.setattr(backend, "_bridge_runtime_state", lambda: state)
    revisions = []

    def set_target(target, width):
        revisions.append((np.asarray(target), width))
        return len(revisions)

    monkeypatch.setattr(backend, "_set_targets", set_target)
    monkeypatch.setattr(
        backend,
        "_wait_target_ack",
        lambda revision, **kwargs: {
            "target_revision": revision,
            "bridge_reply": {"ok": True, "sequence": revision},
        },
    )
    requested = pose.copy()
    requested[0, 3] += 0.04

    result = backend.stream_pose_target(
        "quest",
        requested,
        0.04,
        max_translation_step_m=0.01,
        max_rotation_step_rad=0.05,
    )

    target, width = revisions[-1]
    assert result["ok"] is True
    assert width == pytest.approx(0.04)
    assert np.max(np.abs(target - np.asarray(state["q"]))) <= 0.03 + 1e-12


def test_stream_control_rejects_wrong_owner(backend):
    backend._enabled = True
    backend._chunk_active = True
    backend._stream_owner = "quest-a"
    with pytest.raises(ValueError, match="not owned"):
        backend.stream_pose_target(
            "quest-b",
            np.eye(4),
            0.04,
            max_translation_step_m=0.01,
            max_rotation_step_rad=0.05,
        )


def test_fault_history_argument_does_not_change_robot_target(backend, tmp_path):
    backend._fault_log_path = tmp_path / "fault.csv"
    command = backend._bridge_command()
    assert command[command.index("--fault-log") + 1] == str(tmp_path / "fault.csv")
    assert command[-1] == "--mock"


@pytest.mark.parametrize(
    "patch",
    [
        {"stopping": True},
        {"state_age_s": 0.051},
        {"state_age_s": -0.001},
        {"state_age_s": float("nan")},
        {"gripper_age_s": 0.501},
        {"gripper_age_s": None},
    ],
)
def test_original_robolab_feedback_checks_reject_before_tracking(backend, patch):
    state = _bridge_state()
    state.update(patch)

    class Client:
        def state(self):
            return state

        def hold(self, **kwargs):
            pytest.fail("invalid feedback must not send a hold heartbeat")

        def command(self, **kwargs):
            pytest.fail("invalid feedback must not send a tracking command")

    backend._bridge_client = Client()
    backend._enabled = True
    backend._command_loop()
    assert backend.control_status()["motion_enabled"] is False
    assert backend._bridge_error


def test_original_robolab_feedback_age_boundaries_remain_valid(backend):
    state = _bridge_state()
    state.update(state_age_s=0.05, gripper_age_s=0.5)
    backend._validate_bridge_feedback(state)


def test_cartesian_stall_stops_before_primitive_timeout(backend, monkeypatch):
    from scipy.spatial.transform import Rotation

    clock = [0.0]
    state = _bridge_state()
    pose = np.eye(4)
    pose[:3, :3] = Rotation.from_euler("xyz", [3.14, 0, 0]).as_matrix()
    pose[:3, 3] = [0.45, 0, 0.2]
    state["O_T_EE"] = pose.flatten(order="F").tolist()
    backend._enabled = True
    backend._translation_tolerance = 0.0008
    backend._cartesian_progress_timeout_s = 0.2
    backend._primitive_timeout_s = 5
    sent = []
    stopped = []
    monkeypatch.setattr(backend, "_bridge_runtime_state", lambda: state)
    monkeypatch.setattr(backend, "_set_targets", lambda q, w: sent.append(q))
    monkeypatch.setattr(
        backend,
        "_plan_cartesian_target",
        lambda state, target: {"q_target": [0.01] * 7, "steps": 1},
    )
    monkeypatch.setattr(backend, "stop", lambda: stopped.append(True))
    monkeypatch.setattr("robots.franka.native_backend.time.monotonic", lambda: clock[0])
    monkeypatch.setattr(
        "robots.franka.native_backend.time.sleep",
        lambda duration: clock.__setitem__(0, clock[0] + 0.1),
    )
    with pytest.raises(RuntimeError, match="no measurable progress"):
        backend.move_delta([0.003, 0, 0])
    assert stopped == [True]
    assert sent
    assert clock[0] < backend._primitive_timeout_s


@pytest.mark.parametrize("timeout", [0, -1, float("nan"), float("inf")])
def test_cartesian_progress_timeout_requires_finite_positive_value(tmp_path, timeout):
    config = _config(tmp_path)
    config["native_control"]["cartesian_progress_timeout_s"] = timeout
    with pytest.raises(ValueError, match="cartesian_progress_timeout_s"):
        NativeBackend(config)


def test_cartesian_goal_is_latched_despite_unequal_joint_response(backend, monkeypatch):
    from scipy.spatial.transform import Rotation

    clock = [0.0]
    seed = _bridge_state()
    pose = np.eye(4)
    pose[:3, :3] = Rotation.from_euler("xyz", [3.14, 0, 0]).as_matrix()
    pose[:3, 3] = [0.45, 0, 0.2]
    seed["O_T_EE"] = pose.flatten(order="F").tolist()
    lagged = dict(seed, q=[0.001, 0.02, 0.003, 0.004, 0.005, 0.006, 0.007])
    reached = dict(lagged)
    final_pose = pose.copy()
    final_pose[0, 3] += 0.01
    reached["O_T_EE"] = final_pose.flatten(order="F").tolist()
    states = iter([seed, seed, seed, lagged, reached])
    goal = [0.01, 0.03, 0.02, 0.03, 0.01, 0.01, 0.01]
    plans, sent = [], []
    backend._enabled = True
    backend._translation_tolerance = 0.001
    monkeypatch.setattr(backend, "_bridge_runtime_state", lambda: next(states))

    def plan(state, target):
        plans.append(state)
        return {"q_target": goal, "steps": 4}

    monkeypatch.setattr(backend, "_plan_cartesian_target", plan)
    monkeypatch.setattr(backend, "_set_targets", lambda q, w: sent.append(q.copy()))
    monkeypatch.setattr("robots.franka.native_backend.time.monotonic", lambda: clock[0])
    monkeypatch.setattr(
        "robots.franka.native_backend.time.sleep",
        lambda t: clock.__setitem__(0, clock[0] + 0.1),
    )
    result = backend.move_delta([0.01, 0, 0])
    assert plans == [seed]
    assert len(sent) == 2 and all(np.array_equal(q, goal) for q in sent)
    assert result["planner"] == "robolab_latched_target"
    assert result["q_target"] == goal


def test_cartesian_plan_validates_path_before_any_target_is_sent(
    backend, tmp_path, monkeypatch
):
    from types import SimpleNamespace

    from scipy.spatial.transform import Rotation

    executable = tmp_path / "planner"
    executable.touch()
    backend.settings["cartesian_planner"] = str(executable)
    state = _bridge_state()
    pose = np.eye(4)
    pose[:3, :3] = Rotation.from_euler("xyz", [3.14, 0, 0]).as_matrix()
    pose[:3, 3] = [0.45, 0, 0.2]
    state["O_T_EE"] = pose.flatten(order="F").tolist()
    bad_pose = pose.copy()
    bad_pose[2, 3] = 0.01
    response = {
        "ok": True,
        "q_target": [0.01] * 7,
        "steps": 1,
        "planned_poses": [bad_pose.flatten(order="F").tolist()],
    }
    monkeypatch.setattr(
        "robots.franka.native_backend.subprocess.run",
        lambda *a, **kw: SimpleNamespace(returncode=0, stdout=json.dumps(response)),
    )
    monkeypatch.setattr(
        backend, "_set_targets", lambda *a: pytest.fail("must not send target")
    )
    with pytest.raises(ValueError, match="workspace"):
        backend._plan_cartesian_target(state, pose)


def test_cartesian_plan_reports_original_controller_failure(
    backend, tmp_path, monkeypatch
):
    from types import SimpleNamespace

    executable = tmp_path / "planner"
    executable.touch()
    backend.settings["cartesian_planner"] = str(executable)
    monkeypatch.setattr(
        "robots.franka.native_backend.subprocess.run",
        lambda *a, **kw: SimpleNamespace(
            returncode=1, stderr="RoboLab/FCI seed Jacobian mismatch"
        ),
    )
    with pytest.raises(RuntimeError, match="Jacobian mismatch"):
        backend._plan_cartesian_target(_bridge_state(), np.eye(4))


def test_droid_chunk_discards_tail_and_reobserves_after_eight_steps(
    backend, monkeypatch
):
    backend._enabled = True
    calls = []
    observed = []
    times = []
    clock = [0.0]

    def state():
        calls.append(True)
        return _bridge_state([0.01 * len(calls)] * 7)

    def sleep(delay):
        times.append(delay)
        clock[0] += delay

    def observe():
        observed.append(len(calls))
        return {"states": np.ones(8)}

    monkeypatch.setattr(backend, "_bridge_runtime_state", state)
    monkeypatch.setattr(backend, "get_observation", observe)
    monkeypatch.setattr("robots.franka.native_backend.time.sleep", sleep)
    monkeypatch.setattr("robots.franka.native_backend.time.monotonic", lambda: clock[0])
    actions = np.zeros((15, 8), np.float32)
    actions[:8, :7] = 0.5
    actions[8:, :7] = -1
    result = backend.chunk_step(actions)
    assert result["actions_executed"] == 8
    assert result["actions_predicted"] == 15
    assert observed == [8]
    assert len(calls) == 8
    assert clock[0] == pytest.approx(8 / 15)
    np.testing.assert_allclose(
        backend._target_q, 0.08 + np.array([0.3] * 4 + [0.4] * 3) / 30
    )
    np.testing.assert_allclose(backend._joint_delta_scale, [0.03] * 7)


def test_grasp_repredicts_from_observation_after_each_eight_steps(backend, monkeypatch):
    from types import SimpleNamespace

    from robots.franka.tools import FrankaPrimitives
    from rpent.robots.components.pi05_vla_client import Pi05VLAClient

    backend._enabled = True
    state_reads, observed, requests = [], [], []

    def bridge_state():
        state_reads.append(True)
        return _bridge_state([0.01 * len(state_reads)] * 7)

    def observation():
        observed.append(len(state_reads))
        return {
            "main_images": np.zeros((4, 4, 3), np.uint8),
            "wrist_images": np.ones((4, 4, 3), np.uint8),
            "states": np.r_[[0.01 * len(state_reads)] * 7, 0.0],
        }

    def rpc(method, args=(), **kwargs):
        if method == "vla.status":
            return {"action_chunk": 15, "embodiment": "droid"}
        assert method == "vla.predict"
        requests.append(args[0])
        return np.zeros((1, 15, 8), np.float32)

    monkeypatch.setattr(backend, "_bridge_runtime_state", bridge_state)
    monkeypatch.setattr(backend, "get_observation", observation)
    monkeypatch.setattr(backend, "get_robot_state", lambda: {"ok": True})
    monkeypatch.setattr("robots.franka.native_backend.time.sleep", lambda _: None)
    primitives = FrankaPrimitives(
        env=backend,
        model=Pi05VLAClient(SimpleNamespace(call=rpc), embodiment="droid"),
        task_description="pick",
        check_cancelled=lambda: None,
    )
    result = primitives.vla_grasp("pick", max_chunks=2)
    assert len(state_reads) == 16
    assert observed == [0, 8, 16]
    np.testing.assert_allclose(requests[0]["observation/joint_position"], [0.0] * 7)
    np.testing.assert_allclose(requests[1]["observation/joint_position"], [0.08] * 7)
    assert result.data["chunks_executed"] == 2
    assert result.data["last_chunk"]["actions_executed"] == 8


@pytest.mark.parametrize("operation", ["move_delta", "rotate_delta"])
def test_station_can_disable_tcp_bounds_without_rejecting_cartesian_tools(
    tmp_path, monkeypatch, operation
):
    from scipy.spatial.transform import Rotation

    config = _config(tmp_path)
    config["workspace"]["enforce_tcp_limits"] = False
    backend = NativeBackend(config)
    backend._enabled = True
    state = _bridge_state()
    pose = np.eye(4)
    pose[:3, 3] = [0.56, 0, 0.2]
    pose[:3, :3] = Rotation.from_euler("xyz", [0, 0, 0]).as_matrix()
    state["O_T_EE"] = pose.flatten(order="F").tolist()
    planned = []
    monkeypatch.setattr(backend, "_bridge_runtime_state", lambda: state)
    monkeypatch.setattr(
        backend,
        "_servo_pose",
        lambda target: planned.append(target.copy()) or {"iterations": 1},
    )
    delta = [0.01, 0, 0] if operation == "move_delta" else [0, 0, 0.05]
    result = getattr(backend, operation)(delta)
    assert result["ok"] is True
    assert len(planned) == 1
    assert backend.get_env_meta()["tcp_workspace_limits_enabled"] is False


def test_disabled_tcp_bounds_allow_model_path_outside_former_box(tmp_path, monkeypatch):
    from types import SimpleNamespace

    config = _config(tmp_path)
    config["workspace"]["enforce_tcp_limits"] = False
    backend = NativeBackend(config)
    executable = tmp_path / "planner"
    executable.touch()
    backend.settings["cartesian_planner"] = str(executable)
    state = _bridge_state()
    target = np.eye(4)
    target[:3, 3] = [0.56, 0.12, 0.10]
    response = {
        "ok": True,
        "q_target": [0.01] * 7,
        "steps": 1,
        "planned_poses": [target.flatten(order="F").tolist()],
    }
    monkeypatch.setattr(
        "robots.franka.native_backend.subprocess.run",
        lambda *a, **kw: SimpleNamespace(returncode=0, stdout=json.dumps(response)),
    )
    assert backend._plan_cartesian_target(state, target)["q_target"] == [0.01] * 7


def test_disabled_tcp_bounds_still_reject_nonfinite_pose(tmp_path):
    config = _config(tmp_path)
    config["workspace"]["enforce_tcp_limits"] = False
    backend = NativeBackend(config)
    target = np.eye(4)
    target[0, 3] = np.nan
    with pytest.raises(ValueError, match="finite values"):
        backend._check_workspace_target(target)


def test_disabled_tcp_bounds_preserve_joint_and_primitive_step_limits(tmp_path):
    config = _config(tmp_path)
    config["workspace"]["enforce_tcp_limits"] = False
    backend = NativeBackend(config)
    with pytest.raises(ValueError, match="soft limits"):
        backend._set_targets(np.full(7, 1.1), 0.085)
    with pytest.raises(ValueError, match="translation delta exceeds"):
        backend.move_delta([0.03, 0, 0])
    with pytest.raises(ValueError, match="rotation delta exceeds"):
        backend.rotate_delta([0.2, 0, 0])


@pytest.mark.parametrize("value", ["false", 0, None])
def test_tcp_workspace_switch_requires_boolean(tmp_path, value):
    config = _config(tmp_path)
    config["workspace"]["enforce_tcp_limits"] = value
    with pytest.raises(ValueError, match="enforce_tcp_limits must be a boolean"):
        NativeBackend(config)
