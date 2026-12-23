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

from robots.franka.droid_actions import CONTRACT_ID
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
                "max_tracking_error": [0.05] * 7,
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
                "control_hz": 100.0,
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
        "task_control_version": 1,
        "droid_action_contract": CONTRACT_ID,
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
    sent = []
    monkeypatch.setattr(
        backend,
        "_execute_task",
        lambda **task: sent.append(task) or {"status": "succeeded"},
    )
    monkeypatch.setattr(backend, "get_observation", lambda: {"states": np.zeros(8)})
    actions = np.asarray([[1.0] * 7 + [1.0], [-1.0] * 7 + [0.0]], dtype=np.float32)
    result = backend.chunk_step(actions)
    assert sent == [
        {
            "actions": actions.tolist(),
            "policy_session": 0,
            "reference_lead_rad": 0.05,
            "policy_wait_timeout_s": 5.0,
        }
    ]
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


def test_depth_decoder_applies_offset_only_to_valid_depth():
    camera = _camera("external", depth_mm=500)
    camera["depth_offset_m"] = -0.0115
    depth = NativeBackend._decode_depth_m(camera)
    assert depth[0, 0] == pytest.approx(0.4885)

    camera = _camera("external", depth_mm=0)
    camera["depth_offset_m"] = -0.0115
    assert NativeBackend._decode_depth_m(camera)[0, 0] == 0


def test_depth_decoder_rejects_invalid_offset():
    camera = _camera("external")
    camera["depth_offset_m"] = float("nan")
    with pytest.raises(ValueError, match="depth_offset_m"):
        NativeBackend._decode_depth_m(camera)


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
    backend._pending_task = {"q_target": [0.0] * 7, "gripper_width": 0.085}
    backend._target_revision = 1

    class Client:
        reads = 0

        def heartbeat(self):
            calls.append("heartbeat")

        def state(self):
            self.reads += 1
            state = _bridge_state()
            state.update(
                holding=True,
                hold_ready=True,
                applied_sequence=1,
                task={"sequence": 2, "status": "running"},
            )
            if self.reads == 4:
                backend._command_stop.set()
            return state

        def task(self, **kwargs):
            calls.append((threading.current_thread().name, kwargs))
            return {"sequence": 2}

    backend._bridge_client = Client()
    backend._command_loop()
    tasks = [item for item in calls if isinstance(item, tuple)]
    assert len(tasks) == 1
    assert tasks[0][0] == "MainThread"
    assert tasks[0][1]["state_sequence"] == 11
    assert backend._bridge_error is None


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

    monkeypatch.setattr(backend, "check_bridge_capabilities", lambda: {})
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

    def cancel(**kwargs):
        backend._enabled = False
        backend._require_motion_enabled()

    stopped = []
    monkeypatch.setattr(backend, "_execute_task", cancel)
    monkeypatch.setattr(backend, "stop", lambda: stopped.append(True))
    with pytest.raises(RuntimeError, match="cancelled"):
        backend.chunk_step(np.zeros((2, 8), dtype=np.float32))
    assert stopped == [True]


def test_rpent_motion_tools_share_the_pi05_bridge_target(backend, monkeypatch):
    state = _bridge_state()
    pose = np.diag([1.0, -1.0, -1.0, 1.0])
    pose[:3, 3] = [0.45, 0.0, 0.2]
    state["O_T_EE"] = pose.flatten(order="F").tolist()
    backend._enabled = True
    monkeypatch.setattr(backend, "_bridge_runtime_state", lambda: state)
    monkeypatch.setattr(backend, "_servo_pose", lambda target: {"iterations": 1})
    monkeypatch.setattr(
        backend,
        "_execute_task",
        lambda **task: {"gripper_error_m": 0.0, "submitted": task},
    )

    moved = backend.move_delta([0.01, 0.0, 0.0])
    rotated = backend.rotate_delta([0.0, 0.0, 0.05])
    closed = backend.set_gripper(open=False)

    assert moved["execution"] == "pi05_franka_bridge"
    assert rotated["execution"] == "pi05_franka_bridge"
    assert closed["execution"] == "pi05_franka_bridge"
    assert closed["submitted"]["gripper_width"] == 0.0
    assert closed["submitted"]["q_target"] == state["q"]


def test_command_loop_remains_held_without_a_tool_target(backend):
    calls = []

    class Client:
        reads = 0

        def heartbeat(self):
            calls.append("heartbeat")

        def state(self):
            self.reads += 1
            state = _bridge_state()
            state.update(holding=self.reads > 1, hold_ready=True, applied_sequence=1)
            if self.reads == 4:
                backend._command_stop.set()
            return state

        def cancel(self, **kwargs):
            calls.append("cancel")
            return {"sequence": 1}

        def task(self, **kwargs):
            pytest.fail("no task without a goal")

    backend._bridge_client = Client()
    backend._command_loop()
    assert calls.count("cancel") == 1
    assert calls.count("heartbeat") >= 1
    assert backend._bridge_error is None


def test_tracking_waits_for_first_hold_ack_and_gripper_stop(backend):
    backend._pending_task = {"q_target": [0.0] * 7, "gripper_width": 0.085}
    calls = []
    statuses = iter([(False, 0), (True, 0), (False, 1), (True, 1)])

    class Client:
        def heartbeat(self):
            pass

        def state(self):
            state = _bridge_state()
            ready, applied = next(statuses)
            state.update(hold_ready=ready, applied_sequence=applied)
            return state

        def cancel(self, **kwargs):
            calls.append("cancel")
            return {"sequence": 1}

        def task(self, **kwargs):
            calls.append("task")
            backend._command_stop.set()
            return {"sequence": 2}

    backend._bridge_client = Client()
    backend._command_loop()
    assert calls == ["cancel", "task"]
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
    monkeypatch.setattr(backend, "check_bridge_capabilities", lambda: {})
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

        def claim(self, **kwargs):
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
    backend._pending_task = {"q_target": target, "gripper_width": 0.08}

    class Client:
        def heartbeat(self):
            pass

        def state(self):
            result = _bridge_state([0.001] * 7)
            result.update(hold_ready=True, applied_sequence=1)
            return result

        def hold(self, **kwargs):
            return {"sequence": 1}

        def task(self, **kwargs):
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
    state = _bridge_state()
    pose = np.diag([1.0, -1.0, -1.0, 1.0])
    pose[:3, 3] = [0.45, 0, 0.2]
    state["O_T_EE"] = pose.flatten(order="F").tolist()
    backend._enabled = True
    monkeypatch.setattr(backend, "_bridge_runtime_state", lambda: state)
    monkeypatch.setattr(
        backend,
        "_plan_cartesian_target",
        lambda *args: {"q_target": [0.01] * 7, "steps": 1},
    )

    def failed(**task):
        raise RuntimeError("task made no measurable progress")

    monkeypatch.setattr(backend, "_execute_task", failed)
    stopped = []
    monkeypatch.setattr(backend, "stop", lambda: stopped.append(True))
    with pytest.raises(RuntimeError, match="no measurable progress"):
        backend.move_delta([0.003, 0, 0])
    assert stopped == [True]


@pytest.mark.parametrize("timeout", [0, -1, float("nan"), float("inf")])
def test_cartesian_progress_timeout_requires_finite_positive_value(tmp_path, timeout):
    config = _config(tmp_path)
    config["native_control"]["cartesian_progress_timeout_s"] = timeout
    with pytest.raises(ValueError, match="cartesian_progress_timeout_s"):
        NativeBackend(config)


def test_cartesian_goal_is_latched_despite_unequal_joint_response(backend, monkeypatch):
    state = _bridge_state()
    pose = np.diag([1.0, -1.0, -1.0, 1.0])
    pose[:3, 3] = [0.45, 0, 0.2]
    state["O_T_EE"] = pose.flatten(order="F").tolist()
    backend._enabled = True
    monkeypatch.setattr(backend, "_bridge_runtime_state", lambda: state)
    plans, sent = [], []
    goal = [0.01, 0.03, 0.02, 0.03, 0.01, 0.01, 0.01]

    def plan(seed, target):
        plans.append(seed)
        return {"q_target": goal, "steps": 4}

    monkeypatch.setattr(backend, "_plan_cartesian_target", plan)
    monkeypatch.setattr(
        backend,
        "_execute_task",
        lambda **task: sent.append(task) or {"status": "succeeded"},
    )
    result = backend.move_delta([0.01, 0, 0])
    assert plans == [state]
    assert len(sent) == 1 and sent[0]["q_target"] == goal
    assert sent[0]["target_pose"][12] == pytest.approx(0.46)
    assert sent[0]["translation_tolerance"] == backend._translation_tolerance
    assert result["planning_steps"] == 4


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


def test_droid_chunk_executes_eight_steps_before_reobserving(backend, monkeypatch):
    backend._enabled = True
    calls = []

    def execute(**task):
        calls.append(task)
        return {"status": "succeeded", "actions_executed": 8}

    def observe():
        assert len(calls) == 1
        return {"states": np.ones(8)}

    monkeypatch.setattr(backend, "_execute_task", execute)
    monkeypatch.setattr(backend, "get_observation", observe)
    actions = np.zeros((15, 8), np.float32)
    actions[:8, :7] = 0.5
    actions[8:, :7] = -1
    result = backend.chunk_step(actions)
    assert result["actions_executed"] == 8
    assert result["actions_predicted"] == 15
    assert calls == [
        {
            "actions": actions[:8].tolist(),
            "policy_session": 0,
            "reference_lead_rad": 0.05,
            "policy_wait_timeout_s": 5.0,
        }
    ]


def test_droid_chunk_preserves_explicit_full_prediction_horizon(backend, monkeypatch):
    backend._enabled = True
    backend._droid_actions.execution_horizon = 15
    calls = []

    def execute(**task):
        calls.append(task)
        return {"status": "succeeded", "actions_executed": 15}

    monkeypatch.setattr(backend, "_execute_task", execute)
    monkeypatch.setattr(backend, "get_observation", lambda: {"states": np.ones(8)})
    actions = np.zeros((15, 8), np.float32)
    actions[8:, :7] = -1
    result = backend.chunk_step(actions)
    assert result["actions_executed"] == 15
    assert result["actions_predicted"] == 15
    assert calls == [
        {
            "actions": actions.tolist(),
            "policy_session": 0,
            "reference_lead_rad": 0.05,
            "policy_wait_timeout_s": 5.0,
        }
    ]


def test_grasp_repredicts_from_observation_after_each_eight_steps(backend, monkeypatch):
    from types import SimpleNamespace

    from robots.franka.tools import FrankaPrimitives
    from rpent.robots.components.pi05_vla_client import Pi05VLAClient

    backend._enabled = True
    state_reads, observed, requests = [], [], []

    def execute(**task):
        assert len(task["actions"]) == 8
        state_reads.extend(task["actions"])
        return {"status": "succeeded", "actions_executed": 8}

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

    monkeypatch.setattr(backend, "_execute_task", execute)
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


def test_disabled_tcp_bounds_preserve_joint_limits(tmp_path):
    config = _config(tmp_path)
    config["workspace"]["enforce_tcp_limits"] = False
    backend = NativeBackend(config)
    with pytest.raises(ValueError, match="soft limits"):
        backend._set_targets(np.full(7, 1.1), 0.085)


@pytest.mark.parametrize(
    ("operation", "delta", "axis"),
    [
        ("move_delta", [0.03, 0, 0], "translation"),
        ("rotate_delta", [0.2, 0, 0], "rotation"),
    ],
)
def test_large_primitive_delta_preserves_target_without_step_warning(
    tmp_path, monkeypatch, caplog, operation, delta, axis
):
    from scipy.spatial.transform import Rotation

    config = _config(tmp_path)
    config["workspace"]["enforce_tcp_limits"] = False
    backend = NativeBackend(config)
    backend._enabled = True
    targets = []
    monkeypatch.setattr(backend, "_bridge_runtime_state", _bridge_state)

    def servo(target):
        targets.append(target.copy())
        return {"iterations": 1}

    monkeypatch.setattr(backend, "_servo_pose", servo)
    result = getattr(backend, operation)(delta)
    assert result["ok"] is True
    assert len(targets) == 1
    if axis == "translation":
        assert targets[0][:3, 3] == pytest.approx(delta)
    else:
        assert Rotation.from_matrix(targets[0][:3, :3]).as_rotvec() == pytest.approx(
            delta
        )
    assert "warnings" not in result
    assert "recommended" not in caplog.text
    assert not caplog.records


@pytest.mark.parametrize("operation", ["move_delta", "rotate_delta"])
def test_large_primitive_delta_does_not_bypass_motion_enable(backend, operation):
    with pytest.raises(RuntimeError, match="cancelled by disarm"):
        getattr(backend, operation)([0.2, 0, 0])


def test_large_translation_does_not_bypass_enabled_workspace(backend, monkeypatch):
    backend._enabled = True
    state = _bridge_state()
    pose = np.diag([1.0, -1.0, -1.0, 1.0])
    pose[:3, 3] = [0.45, 0, 0.2]
    state["O_T_EE"] = pose.flatten(order="F").tolist()
    monkeypatch.setattr(backend, "_bridge_runtime_state", lambda: state)
    monkeypatch.setattr(
        backend, "_servo_pose", lambda _: pytest.fail("invalid target reached servo")
    )
    with pytest.raises(ValueError, match="workspace"):
        backend.move_delta([0.2, 0, 0])


@pytest.mark.parametrize("value", ["false", 0, None])
def test_tcp_workspace_switch_requires_boolean(tmp_path, value):
    config = _config(tmp_path)
    config["workspace"]["enforce_tcp_limits"] = value
    with pytest.raises(ValueError, match="enforce_tcp_limits must be a boolean"):
        NativeBackend(config)


def test_home_requires_config_and_enabled_motion(backend):
    with pytest.raises(ValueError, match="home_q is not configured"):
        backend.home()

    backend._home_q = np.zeros(7)
    with pytest.raises(RuntimeError, match="motion must be enabled"):
        backend.home()


def test_home_reaches_target_then_opens_gripper(backend, monkeypatch):
    target = np.array([0.1, -0.2, 0.1, -0.3, 0.1, 0.2, 0.0])
    backend._home_q = target
    backend._enabled = True
    monkeypatch.setattr(
        backend, "_bridge_runtime_state", lambda: _bridge_state(width=0.02)
    )
    sent = []
    monkeypatch.setattr(
        backend,
        "_execute_task",
        lambda **task: sent.append(task) or {"status": "succeeded"},
    )
    result = backend.home()
    assert result["target_q"] == pytest.approx(target)
    assert result["gripper_width"] == backend._gripper_max_width
    assert sent[0]["motion_profile"] == "home"
    assert sent[0]["gripper_width"] == 0.02
    assert sent[0]["joint_tolerance"] == backend._home_tolerance
    # The home profile freezes the gripper in the C++ executor, so opening it
    # is a separate task at the settled home pose.
    assert sent[1]["q_target"] == target.tolist()
    assert sent[1]["gripper_width"] == backend._gripper_max_width
    assert backend._chunk_active is False


def test_home_failure_stops_bridge_session(backend, monkeypatch):
    backend._home_q = np.zeros(7)
    backend._enabled = True
    backend._home_timeout_s = 0.01
    monkeypatch.setattr(backend, "_bridge_runtime_state", lambda: _bridge_state())
    stopped = []

    def stop():
        stopped.append(True)
        backend._enabled = False
        return {}

    monkeypatch.setattr(backend, "stop", stop)
    with pytest.raises(TimeoutError, match="task result"):
        backend.home()
    assert stopped == [True]


def test_command_loop_uses_absolute_deadlines_without_catchup_bursts(
    backend, monkeypatch
):
    waits = []

    class StopEvent:
        def is_set(self):
            return len(waits) >= 3

        def wait(self, delay):
            waits.append(delay)

        def set(self):
            pass

    class Client:
        def heartbeat(self):
            pass

        def state(self):
            state = _bridge_state()
            state.update(holding=True, hold_ready=True, applied_sequence=1)
            return state

        def task(self, **kwargs):
            pytest.fail("polling must not generate tasks")

    backend._control_hz = 100.0
    backend._command_stop = StopEvent()
    backend._bridge_client = Client()
    backend._command_loop()
    assert waits == [0.1, 0.1, 0.1]


def test_robolab_command_thread_uses_separate_cpu_and_short_gil_interval(
    tmp_path, monkeypatch
):
    config = _config(tmp_path)
    config["native_control"].update(cpu=19, command_cpu=13, gil_switch_interval_s=0.001)
    backend = NativeBackend(config)
    monkeypatch.setattr(
        "robots.franka.native_backend.os.sched_getaffinity", lambda _: {13, 19}
    )
    affinity = []
    intervals = []
    monkeypatch.setattr(
        "robots.franka.native_backend.os.sched_setaffinity",
        lambda pid, cpus: affinity.append((pid, cpus)),
    )
    monkeypatch.setattr(
        "robots.franka.native_backend.sys.setswitchinterval", intervals.append
    )

    backend._configure_command_thread()

    assert affinity == [(0, {13})]
    assert intervals == [0.001]
    status = backend.control_status()
    assert status["configured_control_cpu"] == 19
    assert status["configured_command_cpu"] == 13


@pytest.mark.parametrize(
    "settings",
    [
        {"cpu": 13, "command_cpu": 13},
        {"command_cpu": -1},
        {"gil_switch_interval_s": 0.01},
    ],
)
def test_invalid_robolab_command_thread_settings_are_rejected(tmp_path, settings):
    config = _config(tmp_path)
    config["native_control"].update(settings)
    with pytest.raises(ValueError):
        NativeBackend(config)


def test_feedback_timeout_retains_diagnostics_after_bridge_cleanup(
    backend, monkeypatch
):
    state = _bridge_state()
    state.update(
        state_age_s=0.0517,
        callback_count=100,
        callback_gap_count=8,
        max_callback_gap_s=0.004,
        control_command_success_rate=0.75,
    )

    class Client:
        def state(self):
            return state

        def stop(self):
            return {"ok": True}

    state.update(
        dq=[0.0, 0.012, 0.0, 0.0, 0.0, 0.0, 0.0],
        q_reference=[0.01] * 7,
        holding=True,
        hold_ready=False,
        arm_held=False,
        grip_hold=True,
        grip_stop_epoch=1,
        grip_stop_ack=1,
        applied_sequence=21,
    )
    backend._enabled = True
    backend._bridge_client = Client()
    backend._command_loop()
    status = backend.control_status()
    assert status["motion_enabled"] is False
    assert status["pi05_bridge"]["running"] is False
    assert status["last_fault"]["feedback"]["state_age_s"] == 0.0517
    assert status["last_fault"]["feedback"]["control_command_success_rate"] == 0.75
    assert status["last_fault"]["error"] == status["pi05_bridge"]["error"]
    for key in (
        "q",
        "dq",
        "q_reference",
        "holding",
        "hold_ready",
        "arm_held",
        "grip_hold",
        "grip_stop_epoch",
        "grip_stop_ack",
        "applied_sequence",
    ):
        assert status["last_fault"]["feedback"][key] == state[key]


def test_new_bridge_session_clears_old_result_but_preserves_fault_history(
    backend, monkeypatch
):
    from types import SimpleNamespace

    backend._last_result = {"ok": False, "bridge_error": "old timeout"}
    backend._last_fault = {"error": "old timeout", "host_time_s": 1.0}
    backend._last_command_audit = {"sequence": 99}
    backend._bridge_error = "old timeout"
    monkeypatch.setattr(backend, "check_bridge_capabilities", lambda: {})
    backend._bridge_executable = backend._socket_path.parent / "bridge"
    backend._bridge_executable.touch()
    monkeypatch.setattr(backend, "_validate_hardware_config", lambda: None)
    monkeypatch.setattr(
        "robots.franka.native_backend.subprocess.Popen",
        lambda *a, **k: SimpleNamespace(poll=lambda: None),
    )
    monkeypatch.setattr(
        "robots.franka.native_backend.BridgeClient",
        lambda *a, **k: SimpleNamespace(state=_bridge_state, claim=lambda **kwargs: {}),
    )
    monkeypatch.setattr(
        "robots.franka.native_backend.threading.Thread",
        lambda **kwargs: SimpleNamespace(start=lambda: None, is_alive=lambda: True),
    )
    backend._start_bridge()
    status = backend.control_status()
    assert status["motion_enabled"] is True
    assert status["last_result"] is None
    assert status["pi05_bridge"]["error"] is None
    assert status["pi05_bridge"]["last_command"] is None
    assert status["last_fault"] == {"error": "old timeout", "host_time_s": 1.0}


@pytest.mark.parametrize(
    "condition", ["held", "tracking", "stale", "not_held", "new_target"]
)
def test_plan_envelope_rejection_preserves_only_unchanged_fresh_hold(
    backend, tmp_path, monkeypatch, condition
):
    from types import SimpleNamespace

    from robots.franka.native_backend import CartesianPlanRejected

    executable = tmp_path / "planner"
    executable.touch()
    backend.settings["cartesian_planner"] = str(executable)
    backend._enabled = True
    backend._tracking_requested = condition == "tracking"
    state = _bridge_state()
    state.update(holding=True, hold_ready=condition != "not_held")
    reads = []

    def feedback():
        reads.append(True)
        if condition == "stale" and len(reads) > 1:
            raise RuntimeError("stale feedback")
        return state

    monkeypatch.setattr(backend, "_bridge_runtime_state", feedback)

    def reject(*args, **kwargs):
        if condition == "new_target":
            backend._target_revision += 1
        return SimpleNamespace(
            returncode=1, stderr="Cartesian plan exceeds 0.05 rad seed envelope"
        )

    monkeypatch.setattr("robots.franka.native_backend.subprocess.run", reject)
    monkeypatch.setattr(
        backend,
        "_set_targets",
        lambda *args: pytest.fail("rejected plan must not be sent"),
    )
    stopped = []

    def stop():
        stopped.append(True)
        backend._enabled = False

    monkeypatch.setattr(backend, "stop", stop)
    with pytest.raises(CartesianPlanRejected, match="smaller Cartesian increment"):
        backend._run_exclusive("move_delta", lambda: backend._servo_pose(np.eye(4)))
    assert stopped == ([] if condition == "held" else [True])
    assert backend._enabled is (condition == "held")
    assert backend._last_result["hold_preserved"] is (condition == "held")
    assert backend._chunk_active is False


def test_execution_failure_still_stops_exclusive_operation(backend, monkeypatch):
    backend._enabled = True
    stopped = []
    monkeypatch.setattr(backend, "stop", lambda: stopped.append(True))

    def failed():
        raise RuntimeError("tracking failed")

    with pytest.raises(RuntimeError, match="tracking failed"):
        backend._run_exclusive("move_delta", failed)
    assert stopped == [True]
    assert backend._chunk_active is False


@pytest.mark.parametrize("angle", [0.12, -0.12, 1.1, -1.1, float("nan")])
def test_cartesian_plan_uses_absolute_joint_limits_not_seed_distance(
    backend, tmp_path, monkeypatch, angle
):
    from types import SimpleNamespace

    from scipy.spatial.transform import Rotation

    executable = tmp_path / "planner"
    executable.touch()
    backend.settings["cartesian_planner"] = str(executable)
    target = np.eye(4)

    target[:3, :3] = Rotation.from_euler("xyz", [3.14, 0, 0]).as_matrix()
    target[:3, 3] = [0.45, 0, 0.2]
    response = {
        "ok": True,
        "q_target": [angle] + [0.0] * 6,
        "steps": 12,
        "planned_poses": [target.flatten(order="F").tolist()],
    }
    monkeypatch.setattr(
        "robots.franka.native_backend.subprocess.run",
        lambda *a, **kw: SimpleNamespace(returncode=0, stdout=json.dumps(response)),
    )
    if np.isfinite(angle) and abs(angle) <= 1.0:
        assert (
            backend._plan_cartesian_target(_bridge_state(), target)["q_target"][0]
            == angle
        )
    else:
        with pytest.raises(RuntimeError, match="invalid joint target"):
            backend._plan_cartesian_target(_bridge_state(), target)


def test_remote_lease_cannot_be_renewed_by_backend_heartbeat(backend, monkeypatch):
    clock = [1.0]
    monkeypatch.setattr("robots.franka.native_backend.time.monotonic", lambda: clock[0])
    owner = "a" * 32
    backend.acquire_task_session(owner)
    backend._enabled = True
    clock[0] += 2.1
    calls = []

    class Client:
        def heartbeat(self):
            pytest.fail("expired upstream must not renew bridge health")

        def stop(self):
            calls.append("stop")

    backend._bridge_client = Client()
    backend._command_loop()
    assert calls == ["stop"]
    assert not backend._enabled
    assert "owner session heartbeat expired" in backend._bridge_error
    with pytest.raises(RuntimeError, match="expired"):
        backend.task_session_heartbeat(owner)


def test_task_session_ownership_and_health_bypass_motion_lock(backend):
    facade = NativeFacade(backend)
    owner = "a" * 32
    facade._dispatch("env.task_session.acquire", (), {"owner": owner})
    with facade._dispatch_lock.write():
        assert facade._dispatch("env.task_session.heartbeat", (), {"owner": owner})[
            "ok"
        ]
    with pytest.raises(RuntimeError, match="owns motion"):
        backend.acquire_task_session("b" * 32)
    with pytest.raises(RuntimeError, match="does not own"):
        backend.task_session_heartbeat("b" * 32)
    with pytest.raises(RuntimeError, match="does not own"):
        facade._dispatch("env.chunk_step", (), {"actions": [[0] * 8]})
    backend._chunk_active = True
    with pytest.raises(RuntimeError, match="running task"):
        backend.release_task_session(owner)
    backend._chunk_active = False
    assert backend.release_task_session(owner)["ok"]


@pytest.mark.parametrize(
    "timed_block", [False, True], ids=["fixed-goal", "timed-block"]
)
def test_execute_task_consumes_terminal_result_without_polling_or_resending(
    backend, timed_block
):
    backend._enabled = True
    sent = []
    ready = threading.Event()

    def finish():
        while not ready.wait(0.001):
            with backend._target_condition:
                if backend._pending_task is not None:
                    sent.append(dict(backend._pending_task))
                    backend._task_result = {"status": "succeeded", "sequence": 7}
                    backend._task_result_revision = backend._target_revision
                    backend._pending_task = None
                    backend._target_condition.notify_all()
                    return

    thread = threading.Thread(target=finish)
    thread.start()
    try:
        payload = (
            {"actions": [[0.0] * 8]}
            if timed_block
            else {"q_target": [0.0] * 7, "gripper_width": 0.085}
        )
        result = backend._execute_task(**payload)
    finally:
        ready.set()
        thread.join(timeout=1)
    assert result == {"status": "succeeded", "sequence": 7}
    assert len(sent) == 1
    assert sent[0]["timeout_s"] == backend._primitive_timeout_s
    if timed_block:
        assert "progress_timeout_s" not in sent[0]
    else:
        assert sent[0]["progress_timeout_s"] == backend._cartesian_progress_timeout_s
    assert not backend._tracking_requested


def test_remote_cancel_returns_terminal_hold_without_faulting_session(
    backend, monkeypatch
):
    from robots.franka.native_backend import TaskCancelled

    backend.acquire_task_session("a" * 32)

    def cancelled(**kwargs):
        raise TaskCancelled("arm and gripper held")

    monkeypatch.setattr(backend, "chunk_step", cancelled)
    facade = NativeFacade(backend)
    result = facade._dispatch(
        "env.chunk_step", (), {"_task_owner": "a" * 32, "actions": [[0] * 8]}
    )
    assert result == {
        "ok": False,
        "status": "cancelled",
        "error": "arm and gripper held",
    }
    assert backend.task_session_heartbeat("a" * 32)["ok"]


@pytest.mark.parametrize(
    "response,code",
    [("{}", 0), ("bad json", 0), ('{"protocol":1,"task_control_version":1}', 2)],
)
def test_stale_bridge_fails_offline_before_control_spawn(
    backend, monkeypatch, response, code
):
    from types import SimpleNamespace

    backend._bridge_executable = backend._socket_path.parent / "old-bridge"
    backend._bridge_executable.touch()
    checked = []

    def run(command, **kwargs):
        checked.append(command)
        return SimpleNamespace(returncode=code, stdout=response, stderr="old bridge")

    monkeypatch.setattr("robots.franka.native_backend.subprocess.run", run)
    monkeypatch.setattr(
        "robots.franka.native_backend.subprocess.Popen",
        lambda *a, **k: pytest.fail("must not start hardware"),
    )
    with pytest.raises(RuntimeError, match="task control version 1") as error:
        backend._start_bridge()
    assert str(backend._bridge_executable) in str(error.value)
    assert "build/pi05_control" in str(error.value)
    assert checked == [[str(backend._bridge_executable), "--capabilities"]]
    assert not backend._socket_path.exists()


@pytest.mark.parametrize(
    ("horizon", "capacity"), [(8, None), (8, 7), (8, True), (8, "15"), (15, 8)]
)
def test_bridge_rejects_insufficient_block_capacity_before_spawn(
    backend, monkeypatch, horizon, capacity
):
    from types import SimpleNamespace

    backend._droid_actions.execution_horizon = horizon
    backend._bridge_executable = backend._socket_path.parent / "old-bridge"
    backend._bridge_executable.touch()
    capabilities = {"protocol": 1, "task_control_version": 1}
    if capacity is not None:
        capabilities["max_action_steps"] = capacity
    monkeypatch.setattr(
        "robots.franka.native_backend.subprocess.run",
        lambda *a, **k: SimpleNamespace(
            returncode=0, stdout=json.dumps(capabilities), stderr=""
        ),
    )
    monkeypatch.setattr(
        "robots.franka.native_backend.subprocess.Popen",
        lambda *a, **k: pytest.fail("must not start hardware"),
    )
    with pytest.raises(RuntimeError, match=f"{horizon}-step action block"):
        backend._start_bridge()


def test_bridge_accepts_full_prediction_capacity_offline(backend, monkeypatch):
    from types import SimpleNamespace

    capabilities = {
        "protocol": 1,
        "task_control_version": 1,
        "droid_action_contract": CONTRACT_ID,
        "max_action_steps": 15,
        "hardware_backend": True,
    }
    backend._bridge_mock = False
    monkeypatch.setattr(
        "robots.franka.native_backend.subprocess.run",
        lambda *a, **k: SimpleNamespace(
            returncode=0, stdout=json.dumps(capabilities), stderr=""
        ),
    )
    assert backend.check_bridge_capabilities()["max_action_steps"] == 15


def test_offline_capability_check_rejects_mock_only_binary_for_hardware(
    backend, monkeypatch
):
    from types import SimpleNamespace

    backend._bridge_mock = False
    monkeypatch.setattr(
        "robots.franka.native_backend.subprocess.run",
        lambda *a, **k: SimpleNamespace(
            returncode=0,
            stdout='{"protocol":1,"task_control_version":1,"max_action_steps":15,"hardware_backend":false}',
            stderr="",
        ),
    )
    with pytest.raises(RuntimeError, match="no hardware backend"):
        backend.check_bridge_capabilities()


def test_network_preflight_uses_check_only_and_reports_sudo_requirement(
    backend, monkeypatch
):
    from types import SimpleNamespace

    backend._bridge_mock = False
    monkeypatch.setattr(backend, "check_bridge_capabilities", lambda: {})
    calls = []
    monkeypatch.setattr(
        "robots.franka.native_backend.subprocess.run",
        lambda command, **kwargs: (
            calls.append(command)
            or SimpleNamespace(returncode=2, stderr="Run sudo preparation", stdout="")
        ),
    )
    with pytest.raises(RuntimeError, match="sudo preparation"):
        backend.check_network_priority()
    assert calls == [[str(backend._bridge_executable), "--check-network", backend.ip]]


def test_progress_fault_retains_tracking_feedback_after_bridge_cleanup(backend):
    state = _bridge_state()
    state.update(
        fault="task made no measurable progress",
        stopping=True,
        state_bridge_receive_s=40.2,
        tau_command=[0.0, 0.0, 0.0, 0.85, 0.0, 0.0, 0.0],
        tau_J_d=[0.0, 0.0, 0.0, 0.86, 0.0, 0.0, 0.0],
        tau_ext_hat_filtered=[0.0, 0.0, 0.0, 0.71, 0.0, 0.0, 0.0],
        task={
            "sequence": 4,
            "status": "failed",
            "translation_error_m": 0.008,
            "rotation_error_rad": 0.002,
            "max_joint_error_rad": 0.009,
            "gripper_error_m": 0.0,
        },
    )

    class Client:
        def state(self):
            return state

        def stop(self):
            return {"ok": True}

    backend._enabled = True
    backend._bridge_client = Client()
    backend._command_loop()
    status = backend.control_status()
    assert status["motion_enabled"] is False
    assert status["pi05_bridge"]["running"] is False
    feedback = status["last_fault"]["feedback"]
    assert feedback["task"] == state["task"]
    assert feedback["O_T_EE"] == state["O_T_EE"]
    assert feedback["gripper_width"] == state["gripper_width"]
    assert feedback["state_bridge_receive_s"] == state["state_bridge_receive_s"]
    assert feedback["tau_command"] == state["tau_command"]
    assert feedback["tau_J_d"] == state["tau_J_d"]
    assert feedback["tau_ext_hat_filtered"] == state["tau_ext_hat_filtered"]
    assert feedback["fault"] == "task made no measurable progress"


@pytest.mark.parametrize(
    "contract", [None, "droid_normalized_joint_velocity_local_limits_v1"]
)
def test_bridge_rejects_old_action_mapping_offline(backend, monkeypatch, contract):
    from types import SimpleNamespace

    capabilities = {
        "protocol": 1,
        "task_control_version": 1,
        "max_action_steps": 15,
        "hardware_backend": True,
        "droid_action_contract": contract,
    }
    monkeypatch.setattr(
        "robots.franka.native_backend.subprocess.run",
        lambda *a, **k: SimpleNamespace(
            returncode=0, stdout=json.dumps(capabilities), stderr=""
        ),
    )
    with pytest.raises(RuntimeError, match="requires DROID action contract"):
        backend.check_bridge_capabilities()


def test_policy_owner_deadline_and_release_require_final_hold(backend, monkeypatch):
    import time

    backend._enabled = True
    backend.acquire_task_session("a" * 32, policy=True)
    assert backend._policy_session > 0
    with pytest.raises(RuntimeError, match="another"):
        backend.acquire_task_session("b" * 32)
    with pytest.raises(RuntimeError, match="finish or stop"):
        backend.release_task_session("a" * 32)
    backend._policy_wait_started = time.monotonic() - 6
    with pytest.raises(RuntimeError, match="policy wait expired"):
        backend.validate_task_session("a" * 32)
    backend._policy_wait_started = None
    backend._policy_finished = True
    backend.release_task_session("a" * 32)
    assert backend._policy_session == 0
    assert backend._upstream_owner is None


def test_chunk_forwards_policy_identity_and_reference_settings(backend, monkeypatch):
    backend._enabled = True
    backend.acquire_task_session("c" * 32, policy=True)
    session = backend._policy_session
    calls = []

    def execute(**kwargs):
        assert backend._policy_wait_started is None
        calls.append(kwargs)
        return {
            "status": "succeeded",
            "policy_session": session,
            "policy_waiting": True,
        }

    monkeypatch.setattr(backend, "_execute_task", execute)
    monkeypatch.setattr(backend, "get_observation", lambda: {"states": np.zeros(8)})
    for _ in range(2):
        result = backend.chunk_step(np.zeros((15, 8)))
        assert backend._policy_wait_started is not None
        assert result["execution"]["policy_waiting"]
    assert [c["policy_session"] for c in calls] == [session, session]
    assert all(c["reference_lead_rad"] == 0.05 for c in calls)


def test_policy_wait_rejects_primitives_and_late_cancelled_prediction(backend):
    backend._enabled = True
    owner = "d" * 32
    backend.acquire_task_session(owner, policy=True)
    with pytest.raises(RuntimeError, match="before primitives"):
        backend.set_gripper(open=False)
    assert backend._pending_task is None
    assert not backend._chunk_active
    assert backend.cancel_task()["status"] == "cancelling"
    with pytest.raises(RuntimeError, match="cancelled"):
        backend.chunk_step(np.zeros((15, 8)))
    with pytest.raises(RuntimeError, match="finish or stop"):
        backend.release_task_session(owner)
    assert backend._pending_task is None
    assert backend._cancel_requested.is_set()


def test_policy_expired_prediction_cannot_clear_wait_deadline(backend):
    import time

    backend._enabled = True
    backend.acquire_task_session("e" * 32, policy=True)
    expired = time.monotonic() - 6
    backend._policy_wait_started = expired
    with pytest.raises(RuntimeError, match="policy wait expired"):
        backend.chunk_step(np.zeros((15, 8)))
    assert backend._policy_wait_started == expired
    assert not backend._chunk_active
    assert backend._pending_task is None


def test_native_pose_rpc_uses_one_ik_goal_with_measured_pose_and_gripper(
    backend, monkeypatch
):
    from scipy.spatial.transform import Rotation

    pose = np.diag([1.0, -1.0, -1.0, 1.0])
    pose[:3, 3] = [0.45, 0.0, 0.2]
    initial = _bridge_state()
    initial["O_T_EE"] = pose.flatten(order="F").tolist()
    target = pose.copy()
    target[:3, 3] += [0.001, 0.002, -0.003]
    target[:3, :3] = (
        Rotation.from_rotvec([0.01, 0.02, -0.03]).as_matrix() @ pose[:3, :3]
    )
    feedback = _bridge_state(width=0.0)
    feedback["O_T_EE"] = target.flatten(order="F").tolist()
    states = iter([initial, feedback])
    monkeypatch.setattr(backend, "_bridge_runtime_state", lambda: next(states))
    backend._enabled = True
    commands = []
    planned_q = [0.06, 0.03, 0.02, 0.03, 0.01, 0.01, 0.01]

    def plan(seed, requested_pose):
        assert seed is initial
        np.testing.assert_allclose(requested_pose, target, atol=1e-10)
        return {"q_target": planned_q, "steps": 2}

    monkeypatch.setattr(backend, "_plan_cartesian_target", plan)
    monkeypatch.setattr(
        backend,
        "_execute_task",
        lambda **kwargs: commands.append(kwargs) or {"status": "succeeded"},
    )
    facade = NativeFacade(backend)
    owner = "a" * 32
    facade._dispatch("env.task_session.acquire", (), {"owner": owner})
    args = {
        "delta_xyz": [0.001, 0.002, -0.003],
        "delta_rotvec": [0.01, 0.02, -0.03],
        "gripper_open": False,
    }
    with pytest.raises(RuntimeError, match="does not own motion"):
        facade._dispatch("env.move_pose_delta", (), {**args, "_task_owner": "b" * 32})
    result = facade._dispatch("env.move_pose_delta", (), {**args, "_task_owner": owner})
    assert len(commands) == 1
    assert commands[0]["q_target"] == planned_q
    assert commands[0]["gripper_width"] == 0.0
    assert commands[0]["translation_tolerance"] == backend._translation_tolerance
    assert result["status"] == "succeeded"
    assert result["observed_pose"] == feedback["O_T_EE"]


def test_wrist_observation_does_not_request_external_camera(backend, monkeypatch):
    def camera(role):
        assert role == "wrist"
        return _png(), {}

    monkeypatch.setattr(backend, "camera_frame", camera)
    monkeypatch.setattr(
        backend, "_bridge_runtime_state", lambda: _bridge_state(width=0.04)
    )
    obs = NativeFacade(backend)._dispatch("env.get_wrist_observation", (), {})
    np.testing.assert_array_equal(obs["wrist_images"], [[[1, 2, 3]]])
    assert obs["tcp_pose"] == [0, 0, 0, 0, 0, 0, 1]
    assert obs["gripper_width_m"] == 0.04


def test_smolvla_prefix_uses_one_native_joint_block_and_returns_feedback(
    backend, monkeypatch
):
    from scipy.spatial.transform import Rotation

    pose = np.diag([1.0, -1.0, -1.0, 1.0])
    pose[:3, 3] = [0.45, 0.0, 0.2]
    seed = _bridge_state(q=[0.1] * 7)
    seed["O_T_EE"] = pose.flatten(order="F").tolist()
    observed = _bridge_state(width=0.0)
    observed["O_T_EE"] = seed["O_T_EE"].copy()
    observed["O_T_EE"][12] += 0.007
    frames = iter((seed, observed))
    monkeypatch.setattr(backend, "_bridge_runtime_state", lambda: next(frames))
    backend._enabled = True
    backend._droid_actions.execution_horizon = 3
    owner = "s" * 32
    backend.acquire_task_session(owner, policy=True)
    session = backend._policy_session
    targets, calls = [], []

    def plan(planning_seed, target):
        assert planning_seed is seed
        assert backend._policy_wait_started is not None
        targets.append(target)
        q = list(seed["q"])
        q[0] += target[0, 3] - pose[0, 3]
        return {"q_target": q}

    def fire(**kwargs):
        assert backend._policy_wait_started is None
        calls.append(kwargs)
        return {"status": "succeeded", "actions_executed": 3}

    monkeypatch.setattr(backend, "_plan_cartesian_target", plan)
    monkeypatch.setattr(backend, "_execute_task", fire)
    result = NativeFacade(backend)._dispatch(
        "env.smolvla_chunk_step",
        (),
        {
            "_task_owner": owner,
            "actions": [
                [0.2, 0, 0, 0, 0, 0, -1],
                [0.4, 0, 0, 0, 0, 0.1, 1],
                [-0.2, 0, 0, 0, 0, 0, 0],
                [1, 0, 0, 0, 0, 0, -1],
            ],
        },
    )
    np.testing.assert_allclose([goal[0, 3] for goal in targets], [0.46, 0.47, 0.44])
    np.testing.assert_allclose(
        targets[1][:3, :3],
        Rotation.from_rotvec([0, 0, 0.05]).as_matrix() @ pose[:3, :3],
        atol=1e-8,
    )
    assert len(calls) == 1
    assert calls[0]["policy_session"] == session
    assert calls[0]["reference_lead_rad"] == 0.05
    assert set(calls[0]) == {
        "actions",
        "policy_session",
        "reference_lead_rad",
        "policy_wait_timeout_s",
    }
    wire = np.array(calls[0]["actions"])
    np.testing.assert_allclose(
        wire[:, :7], [[0.05] + [0] * 6, [0.1] + [0] * 6, [-0.05] + [0] * 6]
    )
    np.testing.assert_array_equal(wire[:, 7], [0, 1, 1])
    assert result["actions_requested"] == 4
    assert result["actions_executed"] == 3
    assert result["observed_pose"] == observed["O_T_EE"]
    assert backend._policy_wait_started is not None


def test_smolvla_cancel_while_planning_cannot_dispatch_block(backend, monkeypatch):
    from robots.franka.native_backend import TaskCancelled

    state = _bridge_state()
    backend._enabled = True
    backend.config["robot"]["ip"] = "127.0.0.1"
    backend.acquire_task_session("s" * 32, policy=True)
    monkeypatch.setattr(backend, "_bridge_runtime_state", lambda: state)

    def cancel_while_planning(actions, seed):
        backend.cancel_task()
        return np.zeros((1, 8))

    monkeypatch.setattr(backend, "_plan_smolvla_block", cancel_while_planning)
    monkeypatch.setattr(
        backend, "_execute_task", lambda **_: pytest.fail("cancelled plan dispatched")
    )
    with pytest.raises(TaskCancelled, match="before block submission"):
        backend.smolvla_chunk_step(np.zeros((1, 7)))
    assert backend._pending_task is None
