# Copyright 2026 The RPent Authors. Apache-2.0.
"""Direct pi0.5-DROID Franka backend using the local Unix-socket bridge."""

from __future__ import annotations

import base64
import json
import os
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request
from collections.abc import Callable
from pathlib import Path
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from pi05_control.python.bridge_client import BridgeClient, BridgeError
from robots.franka.camera_calibration import (
    load_native_calibrations,
    validate_camera_contract,
    validate_wrist_ee_contract,
)
from robots.franka.droid_actions import CONTRACT_ID, DroidActionAdapter
from robots.franka.smolvla_actions import decode_libero_action
from rpent.utils.logging import get_logger

logger = get_logger("franka_native")

ROOT = Path(__file__).resolve().parents[2]
ROBOLAB_HOME_Q = [
    0.0,
    -0.6283185307179586,
    0.0,
    -2.5132741228718345,
    0.0,
    1.8849555921538759,
    0.0,
]


class TaskCancelled(RuntimeError):
    """The executor completed an explicitly requested cancellation hold."""


class CartesianPlanRejected(RuntimeError):
    """A local planning envelope rejected a target before transmission."""


class NativeBackend:
    """Own one bridge process and expose RPent's observation/action contract."""

    def __init__(self, config: dict[str, Any]) -> None:
        self.config = config
        robot = config["robot"]
        if robot.get("backend") != "pi05_droid":
            raise ValueError("Native backend requires robot.backend: pi05_droid")
        if not isinstance(robot.get("ip"), str) or not robot["ip"].strip():
            raise ValueError("robot.ip is not configured; pass --robot-ip at startup")
        self.ip = robot["ip"]
        self._camera_calibrations = load_native_calibrations(config, self.ip)
        self.settings = dict(config.get("native_control", {}))
        self._control_cpu = self.settings.get("cpu")
        self._command_cpu = self.settings.get("command_cpu")
        self._gil_switch_interval_s = float(
            self.settings.get("gil_switch_interval_s", 0.001)
        )
        for name, cpu in (
            ("cpu", self._control_cpu),
            ("command_cpu", self._command_cpu),
        ):
            if cpu is not None and (type(cpu) is not int or cpu < 0):
                raise ValueError(
                    f"native_control.{name} must be a non-negative integer"
                )
        if self._command_cpu is not None and self._command_cpu == self._control_cpu:
            raise ValueError("native_control.command_cpu must differ from control cpu")
        if not 0.001 <= self._gil_switch_interval_s <= 0.005:
            raise ValueError(
                "native_control.gil_switch_interval_s must be in [0.001, 0.005]"
            )
        self.bridge = dict(self.settings.get("pi05_bridge", {}))
        self._bridge_enabled = bool(self.bridge.get("enabled", True))
        self._bridge_mock = bool(self.bridge.get("mock", False))
        self._bridge_executable = self._root_path(
            self.bridge.get(
                "executable", "build/pi05_control/robolab_pi05_franka_bridge"
            )
        )
        self._bridge_config_path = self._root_path(
            self.bridge.get("config", "pi05_control/config/bridge.real.example.json")
        )
        self._socket_path = Path(
            self.bridge.get("socket", "/tmp/rpent-pi05-franka.sock")
        )
        self._control_hz = float(self.bridge.get("control_hz", 15.0))
        self._startup_timeout_s = float(self.bridge.get("startup_timeout_s", 5.0))
        if self._control_hz <= 0:
            raise ValueError("pi05_bridge.control_hz must be positive")
        if self._startup_timeout_s <= 0:
            raise ValueError("pi05_bridge.startup_timeout_s must be positive")
        self._bridge_calibration = self._load_bridge_config()
        # The bridge's own C++ config enforces the [0.6, 5.0] session_timeout_s
        # range at startup; this backend never consumes that value.
        validate_wrist_ee_contract(
            self._camera_calibrations,
            self._bridge_calibration.get("expected_desk_tool"),
        )
        self._joint_delta_scale = self._joint_vector("joint_delta_scale")
        self._joint_lower = self._joint_vector("joint_lower")
        self._joint_upper = self._joint_vector("joint_upper")
        self._droid_actions = DroidActionAdapter(
            dict(self.settings.get("droid_actions", {})),
            self._bridge_calibration,
            control_hz=self._control_hz,
        )
        # DroidActionAdapter above already requires a positive finite value
        # from the same bridge calibration; the bridge's C++ config repeats it.
        self._gripper_max_width = float(self._bridge_calibration["gripper_max_width"])
        workspace = dict(config.get("workspace", {}))
        self._enforce_tcp_limits = workspace.get("enforce_tcp_limits", True)
        if type(self._enforce_tcp_limits) is not bool:
            raise ValueError("workspace.enforce_tcp_limits must be a boolean")
        self._workspace_min = np.asarray(
            workspace.get("ee_pose_limit_min", [-np.inf] * 6), dtype=float
        )
        self._workspace_max = np.asarray(
            workspace.get("ee_pose_limit_max", [np.inf] * 6), dtype=float
        )
        if (
            self._workspace_min.shape != (6,)
            or self._workspace_max.shape != (6,)
            or not np.all(self._workspace_min < self._workspace_max)
        ):
            raise ValueError("workspace pose limits must be two ordered six-vectors")
        self._max_translation_step = float(
            self.settings.get("max_translation_step_m", 0.02)
        )
        self._max_rotation_step = float(self.settings.get("max_rotation_step_rad", 0.1))
        self._cartesian_damping = float(self.settings.get("cartesian_damping", 0.08))
        if (
            self._max_translation_step <= 0
            or self._max_rotation_step <= 0
            or self._cartesian_damping <= 0
        ):
            raise ValueError("Cartesian safety parameters must be positive")
        self._primitive_timeout_s = float(
            self.settings.get("primitive_timeout_s", 15.0)
        )
        self._translation_tolerance = float(
            self.settings.get("translation_tolerance_m", 0.005)
        )
        self._rotation_tolerance = float(
            self.settings.get("rotation_tolerance_rad", 0.04)
        )
        self._cartesian_progress_timeout_s = float(
            self.settings.get("cartesian_progress_timeout_s", 1.0)
        )
        if (
            not np.isfinite(self._cartesian_progress_timeout_s)
            or self._cartesian_progress_timeout_s <= 0
        ):
            raise ValueError("cartesian_progress_timeout_s must be positive and finite")
        self._gripper_tolerance = float(self.settings.get("gripper_tolerance_m", 0.003))
        home_q = self.settings.get("home_q")
        self._home_q = None if home_q is None else np.asarray(home_q, dtype=float)
        self._home_tolerance = float(self.settings.get("home_tolerance_rad", 0.03))
        self._home_timeout_s = float(self.settings.get("home_timeout_s", 20.0))
        if self._home_q is not None and (
            self._home_q.shape != (7,) or not np.isfinite(self._home_q).all()
        ):
            raise ValueError("native_control.home_q must contain seven finite values")
        if self._home_q is not None and (
            np.any(self._home_q < self._joint_lower)
            or np.any(self._home_q > self._joint_upper)
        ):
            raise ValueError("native_control.home_q exceeds configured soft limits")
        if (
            min(
                self._primitive_timeout_s,
                self._translation_tolerance,
                self._rotation_tolerance,
                self._gripper_tolerance,
                self._home_tolerance,
                self._home_timeout_s,
            )
            <= 0
        ):
            raise ValueError("primitive and home timeouts/tolerances must be positive")

        devices = config["cameras"]["devices"]
        self._camera_serials = {
            str(name): str(device["serial"]) for name, device in devices.items()
        }
        configured_urls = self.settings.get("camera_urls", {})
        self.camera_urls = {
            str(role): str(url) for role, url in configured_urls.items()
        }
        if not self.camera_urls:
            self.camera_urls = {
                "wrist": str(
                    self.settings.get("camera_url", "http://127.0.0.1:8765/raw/wrist")
                )
            }
        first_camera = next(iter(self._camera_serials))
        self._camera_roles = {
            "wrist": next(
                (name for name in self._camera_serials if "wrist" in name),
                first_camera,
            ),
            "external": next(
                (
                    name
                    for name in self._camera_serials
                    if name != first_camera
                    and any(token in name for token in ("external", "base", "third"))
                ),
                None,
            ),
        }
        self.serial = self._camera_serials[self._camera_roles["wrist"]]
        self.reader = ROOT / "build/calibration_tools/read_franka_state"

        self._lock = threading.RLock()
        self._stop_lock = threading.RLock()
        self._bridge_log_path: Path | None = None
        self._fault_log_path: Path | None = None
        self._last_command_audit: dict[str, Any] | None = None
        self._cancel_requested = threading.Event()
        self._pending_task: dict[str, Any] | None = None
        self._task_result: dict[str, Any] | None = None
        self._task_result_revision = 0
        self._upstream_owner: str | None = None
        self._policy_session = 0
        self._policy_counter = 0
        self._policy_wait_started: float | None = None
        self._policy_finished = False
        self._policy_cancelled = False
        self._upstream_heartbeat = 0.0
        self._upstream_timeout_s = 2.0
        self._target_lock = threading.Lock()
        self._target_condition = threading.Condition(self._target_lock)
        self._enabled = False
        self._chunk_active = False
        self._stream_owner: str | None = None
        self._last_result: dict[str, Any] | None = None
        self._bridge_error: str | None = None
        self._last_fault: dict[str, Any] | None = None
        self._bridge_process: subprocess.Popen | None = None
        self._bridge_socket_owned = False
        self._bridge_client: BridgeClient | None = None
        self._command_thread: threading.Thread | None = None
        self._command_stop = threading.Event()
        self._latest_bridge_state: dict[str, Any] | None = None
        self._target_q = np.zeros(7, dtype=float)
        self._target_width = self._gripper_max_width
        self._tracking_requested = False
        self._home_requested = False
        self._target_revision = 0
        self._acknowledged_revision = 0

    @staticmethod
    def _root_path(value: str | Path) -> Path:
        path = Path(value).expanduser()
        return path if path.is_absolute() else ROOT / path

    def _load_bridge_config(self) -> dict[str, Any]:
        try:
            payload = json.loads(self._bridge_config_path.read_text())
        except FileNotFoundError as exc:
            raise ValueError(
                f"pi0.5 bridge config does not exist: {self._bridge_config_path}"
            ) from exc
        except json.JSONDecodeError as exc:
            raise ValueError(
                f"pi0.5 bridge config is not valid JSON: {self._bridge_config_path}"
            ) from exc
        if not isinstance(payload, dict):
            raise ValueError("pi0.5 bridge config must contain a JSON object")
        return payload

    def _joint_vector(self, key: str) -> np.ndarray:
        values = np.asarray(self._bridge_calibration.get(key), dtype=float)
        if values.shape != (7,) or not np.isfinite(values).all():
            raise ValueError(f"{key} must contain seven finite values")
        return values

    def _validate_hardware_config(self) -> None:
        if self._bridge_mock:
            return
        required = (
            "load_mass",
            "load_center",
            "load_inertia",
            "gripper_device",
            "robotiq_open_position",
            "robotiq_closed_position",
            "expected_desk_tool",
        )
        missing = [key for key in required if self._bridge_calibration.get(key) is None]
        if missing or not self._bridge_calibration.get("hardware_verified", False):
            suffix = f" Missing: {', '.join(missing)}." if missing else ""
            raise ValueError(
                "pi0.5 hardware control is not verified; complete payload and "
                f"Robotiq calibration before enabling motion.{suffix}"
            )

        tool = self._bridge_calibration["expected_desk_tool"]
        if not isinstance(tool, dict):
            raise ValueError("expected_desk_tool must be a Desk profile object")
        try:
            mass = float(tool["mass"])
            fields = {
                key: np.asarray(tool[key], dtype=float)
                for key in ("centerOfMass", "inertia", "transformation")
            }
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError(
                "expected_desk_tool contains invalid profile fields"
            ) from exc
        if not np.isfinite(mass) or mass <= 0:
            raise ValueError("expected_desk_tool.mass must be positive and finite")
        for key, count in (("centerOfMass", 3), ("inertia", 9), ("transformation", 16)):
            if fields[key].shape != (count,) or not np.isfinite(fields[key]).all():
                raise ValueError(
                    f"expected_desk_tool.{key} needs {count} finite values"
                )
        transform = fields["transformation"].reshape(4, 4, order="F")
        rotation = transform[:3, :3]
        if (
            not np.allclose(transform[3], [0, 0, 0, 1], atol=1e-6, rtol=0)
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6, rtol=0)
            or not np.isclose(np.linalg.det(rotation), 1, atol=1e-6, rtol=0)
        ):
            raise ValueError(
                "expected_desk_tool.transformation must be a column-major rigid transform"
            )

    def control_status(self) -> dict[str, Any]:
        """Read host control state without opening another FCI connection."""
        with self._lock:
            process = self._bridge_process
            return {
                "backend": "pi05_droid",
                "robot_ip": self.ip,
                "configured_control_cpu": self._control_cpu,
                "configured_command_cpu": self._command_cpu,
                "gil_switch_interval_s": self._gil_switch_interval_s,
                "motion_enabled": self._enabled,
                "executor_task": (self._latest_bridge_state or {}).get("task"),
                "session_loss_policy": "stop",
                "busy": self._chunk_active,
                "stream_owner": self._stream_owner,
                "last_result": self._last_result,
                "last_fault": self._last_fault,
                "pi05_bridge": {
                    "enabled": self._bridge_enabled,
                    "mock": self._bridge_mock,
                    "running": process is not None and process.poll() is None,
                    "command_thread_alive": self._command_thread is not None
                    and self._command_thread.is_alive(),
                    "socket": str(self._socket_path),
                    "error": self._bridge_error,
                    "log_path": str(self._bridge_log_path)
                    if self._bridge_log_path
                    else None,
                    "fault_log_path": str(self._fault_log_path)
                    if self._fault_log_path
                    else None,
                    "last_command": self._last_command_audit,
                },
            }

    def _bridge_command(self) -> list[str]:
        command = [
            str(self._bridge_executable),
            "--config",
            str(self._bridge_config_path),
            "--socket",
            str(self._socket_path),
        ]
        if self._fault_log_path is not None:
            command.extend(("--fault-log", str(self._fault_log_path)))
        if self._bridge_mock:
            command.append("--mock")
        else:
            command.extend(("--robot", self.ip))
        return command

    def _diagnostic_root(self) -> Path:
        """Create owner-only per-launch diagnostics outside the RT callback."""
        directory = self._root_path(self.bridge.get("log_dir", "logs/franka_bridge"))
        directory.mkdir(parents=True, exist_ok=True)
        return directory

    def check_bridge_capabilities(self) -> dict[str, Any]:
        """Check the configured executable without connecting to hardware."""
        executable = self._bridge_executable
        rebuild = (
            "rebuild the configured bridge (default: "
            "cmake --build build/pi05_control -j2)"
        )
        try:
            completed = subprocess.run(
                [str(executable), "--capabilities"],
                capture_output=True,
                text=True,
                timeout=5,
                check=False,
            )
        except (OSError, subprocess.TimeoutExpired) as exc:
            raise RuntimeError(
                f"Cannot check Franka bridge {executable}: {exc}; {rebuild}"
            ) from exc
        try:
            capabilities = json.loads(completed.stdout)
        except (json.JSONDecodeError, TypeError):
            capabilities = None
        if (
            completed.returncode != 0
            or not isinstance(capabilities, dict)
            or type(capabilities.get("task_control_version")) is not int
            or capabilities.get("task_control_version") != 1
            or capabilities.get("protocol") != 1
        ):
            detail = completed.stderr.strip()[-500:]
            raise RuntimeError(
                f"Incompatible Franka bridge {executable}: task control version 1 "
                f"required; {rebuild}. {detail}"
            )
        capacity = capabilities.get("max_action_steps")
        if (
            type(capacity) is not int
            or capacity < self._droid_actions.execution_horizon
        ):
            raise RuntimeError(
                f"Franka bridge {executable} does not support the configured "
                f"{self._droid_actions.execution_horizon}-step action block; {rebuild}"
            )
        if not self._bridge_mock and capabilities.get("hardware_backend") is not True:
            raise RuntimeError(
                f"Franka bridge {executable} has no hardware backend; "
                f"configure PI05_WITH_FRANKA=ON and {rebuild}"
            )
        if capabilities.get("droid_action_contract") != CONTRACT_ID:
            raise RuntimeError(
                f"Franka bridge {executable} requires DROID action contract "
                f"{CONTRACT_ID}; {rebuild}"
            )
        return {"executable": str(executable), **capabilities}

    def check_network_priority(self) -> dict[str, Any]:
        """Verify administrator-prepared networking without contacting hardware."""
        self.check_bridge_capabilities()
        if self._bridge_mock:
            return {"ok": True, "mock": True}
        result = subprocess.run(
            [str(self._bridge_executable), "--check-network", self.ip],
            text=True,
            capture_output=True,
            timeout=5,
            check=False,
        )
        if result.returncode:
            raise RuntimeError(f"FCI network preflight failed: {result.stderr.strip()}")
        return {
            "ok": True,
            "network_priority": "administrator_prepared",
            "detail": result.stdout.strip(),
        }

    def _start_bridge(self) -> None:
        if not self._bridge_enabled:
            raise ValueError("pi0.5 bridge is disabled in native_control")
        if not self._bridge_executable.is_file():
            raise RuntimeError(f"pi0.5 bridge is not built: {self._bridge_executable}")
        if self._socket_path.exists():
            raise RuntimeError(
                f"pi0.5 bridge socket already exists: {self._socket_path}; "
                "stop the owning process or remove a confirmed stale socket"
            )
        self._validate_hardware_config()
        environment = os.environ.copy()
        if self._control_cpu is not None:
            if self._control_cpu not in os.sched_getaffinity(0):
                raise ValueError(
                    "native_control.cpu is outside this process CPU affinity"
                )
            environment["PI05_CONTROL_CPU"] = str(self._control_cpu)
        self.check_bridge_capabilities()
        diagnostic_dir = Path(
            tempfile.mkdtemp(prefix="bridge-", dir=self._diagnostic_root())
        )
        self._bridge_log_path = diagnostic_dir / "bridge.log"
        self._fault_log_path = diagnostic_dir / "fault.csv"
        with self._bridge_log_path.open("ab") as bridge_log:
            process = subprocess.Popen(
                self._bridge_command(),
                stdin=subprocess.DEVNULL,
                stdout=bridge_log,
                stderr=subprocess.STDOUT,
                env=environment,
            )
        # The path was absent before this child was launched, so only this
        # backend may remove it after the child has been reaped.
        self._bridge_socket_owned = True
        client = BridgeClient(
            self._socket_path,
            timeout_s=float(self.bridge.get("request_timeout_s", 0.5)),
        )
        deadline = time.monotonic() + self._startup_timeout_s
        last_error: Exception | None = None
        try:
            while time.monotonic() < deadline:
                if process.poll() is not None:
                    raise RuntimeError(
                        f"pi0.5 bridge exited during startup with code {process.returncode}"
                    )
                try:
                    state = client.state()
                    if state.get("fault"):
                        detail = str(state["fault"])
                        try:
                            log_tail = self._bridge_log_path.read_text(
                                errors="replace"
                            ).splitlines()[-8:]
                        except OSError:
                            log_tail = []
                        if log_tail:
                            detail = f"{detail}; bridge stderr: {' | '.join(log_tail)}"
                        raise RuntimeError(f"pi0.5 bridge fault: {detail}")
                    if state.get("ready") and not state.get("stopped"):
                        self._validate_bridge_feedback(state)
                        if state.get("task_control_version") != 1:
                            raise RuntimeError(
                                f"Incompatible running bridge {self._bridge_executable}: "
                                "task control version 1 required"
                            )
                        if state.get("droid_action_contract") != CONTRACT_ID:
                            raise RuntimeError(
                                "Running bridge DROID action contract mismatch; "
                                "rebuild the configured bridge and restart the Native Env"
                            )
                        client.claim(execution_mode="tasks")
                        claimed = client.state()
                        with self._target_condition:
                            self._target_q = np.asarray(claimed["q"], dtype=float)
                            self._target_width = float(claimed["gripper_width"])
                            self._latest_bridge_state = dict(claimed)
                            self._tracking_requested = False
                            self._target_revision = 0
                            self._acknowledged_revision = 0
                        break
                except (BridgeError, OSError, KeyError, ValueError) as exc:
                    last_error = exc
                time.sleep(0.02)
            else:
                raise TimeoutError(
                    f"pi0.5 bridge did not become ready: {last_error or 'timeout'}"
                )
        except BaseException:
            self._terminate_process(process)
            self._remove_owned_bridge_socket()
            raise

        self._bridge_process = process
        self._cancel_requested.clear()
        self._pending_task = None
        self._task_result = None
        self._task_result_revision = self._target_revision
        self._bridge_client = client
        self._bridge_error = None
        self._last_result = None
        self._last_command_audit = None
        self._enabled = True
        self._command_stop.clear()
        self._command_thread = threading.Thread(
            target=self._command_loop,
            name="rpent-pi05-command",
            daemon=True,
        )
        self._command_thread.start()

    def _validate_bridge_feedback(self, state: dict[str, Any]) -> None:
        """Preserve RoboLab's ready, stopping, and feedback-age checks."""
        if (
            not state.get("ready")
            or state.get("stopped")
            or state.get("stopping")
            or state.get("fault")
        ):
            raise RuntimeError(
                f"pi0.5 bridge unavailable: {state.get('fault') or 'stopping/stopped/not ready'}"
            )
        for key, maximum in (("state_age_s", 0.05), ("gripper_age_s", 0.5)):
            age = state.get(key)
            if (
                not isinstance(age, (int, float))
                or isinstance(age, bool)
                or not np.isfinite(age)
                or not 0 <= age <= maximum
            ):
                raise RuntimeError(f"stale or invalid bridge feedback: {key}={age!r}")

    def _configure_command_thread(self) -> None:
        """Apply RoboLab's Python heartbeat scheduling without RT priority."""
        if self._command_cpu is not None:
            available = os.sched_getaffinity(0)
            if self._command_cpu not in available:
                raise RuntimeError(
                    "native_control.command_cpu is outside the command thread affinity"
                )
            os.sched_setaffinity(0, {self._command_cpu})
        sys.setswitchinterval(self._gil_switch_interval_s)

    def _command_loop(self) -> None:
        state: dict[str, Any] | None = None
        try:
            self._configure_command_thread()
            # State and owner-health traffic is independent of action timing.
            # Never synthesize commands to keep the C++ controller alive.
            heartbeat_at = 0.0
            cancel_sequence: int | None = None
            active_sequence: int | None = None
            active_revision = 0
            while not self._command_stop.is_set():
                client = self._bridge_client
                if client is None:
                    raise RuntimeError("pi0.5 bridge client disappeared")
                with self._lock:
                    if self._upstream_owner is not None and (
                        time.monotonic() - self._upstream_heartbeat
                        > self._upstream_timeout_s
                    ):
                        raise RuntimeError("RPent owner session heartbeat expired")
                    if self._policy_wait_started is not None and (
                        time.monotonic() - self._policy_wait_started
                        > self._droid_actions.policy_wait_timeout_s
                    ):
                        raise RuntimeError(
                            "DROID policy inference/observation wait expired"
                        )
                state = client.state()
                self._validate_bridge_feedback(state)
                now = time.monotonic()
                if now >= heartbeat_at:
                    client.heartbeat()
                    heartbeat_at = now + 0.2
                task = state.get("task", {})
                with self._target_condition:
                    self._latest_bridge_state = dict(state)
                    if (
                        active_sequence is not None
                        and task.get("sequence") == active_sequence
                    ):
                        if task.get("status") in {"succeeded", "cancelled", "failed"}:
                            self._task_result = dict(task)
                            self._task_result_revision = active_revision
                            active_sequence = None
                            self._target_condition.notify_all()
                    pending = self._pending_task
                    revision = self._target_revision
                if self._cancel_requested.is_set():
                    reply = client.cancel(state_sequence=int(state["state_sequence"]))
                    active_sequence = int(reply["sequence"])
                    cancel_sequence = active_sequence
                    with self._target_condition:
                        active_revision = revision
                        self._pending_task = None
                        self._cancel_requested.clear()
                elif pending is not None and (
                    active_sequence is None or pending.get("replaceable", False)
                ):
                    replacing = (
                        pending.get("replaceable", False)
                        and active_sequence is not None
                        and task.get("sequence") == active_sequence
                        and task.get("status") == "running"
                    )
                    continuing_policy = (
                        pending.get("actions") is not None
                        and pending.get("policy_session", 0) != 0
                        and task.get("policy_waiting") is True
                        and task.get("policy_session") == pending.get("policy_session")
                        and task.get("status") == "succeeded"
                    )
                    held = (
                        state.get("hold_ready", False) or replacing or continuing_policy
                    )
                    if not held:
                        if cancel_sequence is None:
                            reply = client.cancel(
                                state_sequence=int(state["state_sequence"])
                            )
                            cancel_sequence = int(reply["sequence"])
                    elif (
                        cancel_sequence is None
                        or int(state.get("applied_sequence", 0)) >= cancel_sequence
                    ):
                        reply = client.task(
                            state_sequence=int(state["state_sequence"]), **pending
                        )
                        active_sequence = int(reply["sequence"])
                        active_revision = revision
                        cancel_sequence = None
                        with self._target_condition:
                            if self._target_revision == revision:
                                self._pending_task = None
                            self._last_command_audit = {
                                "measured_q": list(state["q"]),
                                "measured_dq": list(state["dq"]),
                                "measured_gripper_width": float(state["gripper_width"]),
                                "state_sequence": int(state["state_sequence"]),
                                "state_age_s": float(state["state_age_s"]),
                                "gripper_age_s": float(state["gripper_age_s"]),
                                "bridge_reply": dict(reply),
                                "target_revision": revision,
                                **pending,
                                "gripper_width_target": pending.get("gripper_width"),
                                "state_bridge_receive_s": state.get(
                                    "state_bridge_receive_s"
                                ),
                                "state_client_receive_s": now,
                                "gripper_bridge_read_s": state.get(
                                    "gripper_bridge_read_s"
                                ),
                            }
                            self._acknowledged_revision = revision
                            self._target_condition.notify_all()
                elif (
                    active_sequence is None
                    and not state.get("holding")
                    and cancel_sequence is None
                ):
                    reply = client.cancel(state_sequence=int(state["state_sequence"]))
                    cancel_sequence = int(reply["sequence"])
                self._command_stop.wait(0.1)
        except BaseException as exc:
            if not self._command_stop.is_set():
                with self._lock:
                    self._bridge_error = str(exc)
                    self._enabled = False
                    self._last_result = {"ok": False, "bridge_error": str(exc)}
                    self._last_fault = {
                        "error": str(exc),
                        "host_time_s": time.time(),
                        "bridge_log_path": str(self._bridge_log_path)
                        if self._bridge_log_path
                        else None,
                        "feedback": {
                            key: state[key]
                            for key in (
                                "state_sequence",
                                "state_bridge_receive_s",
                                "task",
                                "O_T_EE",
                                "gripper_width",
                                "q",
                                "dq",
                                "q_reference",
                                "tau_command",
                                "tau_J_d",
                                "tau_ext_hat_filtered",
                                "holding",
                                "hold_ready",
                                "arm_held",
                                "grip_hold",
                                "grip_stop_epoch",
                                "grip_stop_ack",
                                "applied_sequence",
                                "state_age_s",
                                "gripper_age_s",
                                "callback_count",
                                "callback_gap_count",
                                "max_callback_gap_s",
                                "control_command_success_rate",
                                "fault",
                                "ready",
                                "stopping",
                            )
                            if state is not None and key in state
                        },
                    }
                logger.error("Franka bridge stopped: %s", json.dumps(self._last_fault))
                with self._target_condition:
                    self._target_condition.notify_all()
                self._command_stop.set()
                # A faulted bridge still owns the Unix socket and FCI session.
                # Reap it from the sole command-owner thread so a later
                # operator enable starts a fresh bridge instead of colliding
                # with the failed child.
                try:
                    self.stop()
                except Exception as cleanup_error:
                    with self._lock:
                        self._bridge_error = (
                            f"{exc}; bridge cleanup failed: {cleanup_error}"
                        )

    @staticmethod
    def _terminate_process(process: subprocess.Popen | None) -> None:
        if process is None:
            return
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=2)
        else:
            process.wait(timeout=0)

    def _remove_owned_bridge_socket(self) -> None:
        """Remove this backend's socket only after its child is no longer live."""
        if not self._bridge_socket_owned:
            return
        process = self._bridge_process
        if process is not None and process.poll() is None:
            return
        try:
            self._socket_path.unlink(missing_ok=True)
        finally:
            self._bridge_socket_owned = False

    def set_motion_enabled(self, enabled: bool) -> dict[str, Any]:
        """Start or stop the sole FCI-owning pi0.5 bridge session."""
        if type(enabled) is not bool:
            raise ValueError("enabled must be a boolean")
        if not enabled:
            return self.stop()
        with self._lock:
            if self._enabled:
                return self.control_status()
            if self._chunk_active:
                raise ValueError("Another Franka control operation is already running")
            self._upstream_owner = None
            self._policy_session = 0
            self._policy_wait_started = None
            self._policy_finished = False
            self._policy_cancelled = False
            self._start_bridge()
            return self.control_status()

    def stop(self) -> dict[str, Any]:
        """Stop heartbeats, permanently stop this bridge session, and reap it."""
        with self._stop_lock:
            with self._lock:
                self._enabled = False
                self._policy_wait_started = None
                self._policy_session = 0
                self._policy_finished = False
                self._policy_cancelled = False
                self._stream_owner = None
                self._command_stop.set()
                client = self._bridge_client
                thread = self._command_thread
                process = self._bridge_process
            if thread is not None and thread is not threading.current_thread():
                thread.join(timeout=2)
            stop_error: Exception | None = None
            if client is not None:
                try:
                    client.stop()
                except Exception as exc:
                    stop_error = exc
            self._terminate_process(process)
            self._remove_owned_bridge_socket()
            with self._target_condition:
                self._target_condition.notify_all()
            with self._lock:
                self._bridge_client = None
                self._bridge_process = None
                self._command_thread = None
                self._latest_bridge_state = None
                if stop_error is not None:
                    self._last_result = {"ok": False, "stop_error": str(stop_error)}
                status = self.control_status()
            if stop_error is not None and process is not None:
                raise RuntimeError(f"pi0.5 bridge stop was not confirmed: {stop_error}")
            return status

    def acquire_task_session(
        self, owner: str, *, policy: bool = False
    ) -> dict[str, Any]:
        """Bind a remote task caller; local backend health cannot renew this lease."""
        if not isinstance(owner, str) or len(owner) != 32:
            raise ValueError("task owner must be a 32-character identifier")
        if type(policy) is not bool:
            raise ValueError("policy must be a boolean")
        if policy:
            self._require_motion_enabled()
        with self._lock:
            if self._upstream_owner is not None:
                raise RuntimeError("another RPent task session owns motion")
            if self._chunk_active or self._stream_owner is not None:
                raise RuntimeError("local control operation is active")
            self._upstream_owner = owner
            self._upstream_heartbeat = time.monotonic()
            self._policy_finished = False
            self._policy_cancelled = False
            if policy:
                self._policy_counter += 1
                self._policy_session = self._policy_counter
                self._policy_wait_started = self._upstream_heartbeat
        return {
            "ok": True,
            "timeout_s": self._upstream_timeout_s,
            "loss_policy": "stop",
        }

    def task_session_heartbeat(self, owner: str) -> dict[str, Any]:
        """Accept only a live caller's renewal, never resurrect an expired owner."""
        with self._lock:
            self.validate_task_session(owner)
            self._upstream_heartbeat = time.monotonic()
        return {"ok": True}

    def validate_task_session(self, owner: str) -> None:
        with self._lock:
            if owner != self._upstream_owner or owner is None:
                raise RuntimeError("RPent task session does not own motion")
            if time.monotonic() - self._upstream_heartbeat > self._upstream_timeout_s:
                raise RuntimeError("RPent task session expired")
            if self._policy_wait_started is not None and (
                time.monotonic() - self._policy_wait_started
                > self._droid_actions.policy_wait_timeout_s
            ):
                raise RuntimeError("DROID policy wait expired")

    def release_task_session(self, owner: str) -> dict[str, Any]:
        """Release only after execution ended; never detach a live operation."""
        with self._lock:
            if owner != self._upstream_owner:
                raise RuntimeError("RPent task session does not own motion")
            if self._chunk_active:
                raise RuntimeError("cancel or stop the running task before releasing")
            if self._policy_session and not self._policy_finished:
                raise RuntimeError("finish or stop the DROID policy before releasing")
            self._upstream_owner = None
            self._policy_session = 0
            self._policy_wait_started = None
        return {"ok": True}

    def policy_finish(self) -> dict[str, Any]:
        """Drain a policy operation into full arm/gripper hold before release."""
        self._require_motion_enabled()
        with self._target_condition:
            if not self._policy_session or self._chunk_active:
                raise RuntimeError("no idle policy session to finish")
            self._policy_wait_started = None
            self._target_revision += 1
            revision = self._target_revision
            self._cancel_requested.set()
            deadline = time.monotonic() + 3.0
            while self._task_result_revision < revision:
                self._require_motion_enabled()
                if time.monotonic() >= deadline:
                    raise TimeoutError("DROID final hold not acknowledged")
                self._target_condition.wait(0.1)
            if (self._task_result or {}).get("status") != "cancelled":
                raise RuntimeError("DROID final hold did not complete")
            self._policy_finished = True
        return {"ok": True, "status": "held"}

    def cancel_task(self) -> dict[str, Any]:
        """Request C++ cancellation; status confirms when braking/hold completes."""
        self._require_motion_enabled()
        with self._lock:
            if self._policy_session:
                # A late prediction must not revive a cancelled operation.
                self._policy_cancelled = True
            self._cancel_requested.set()
        return {"ok": True, "status": "cancelling"}

    def home(self) -> dict[str, Any]:
        """Reach the home joints, then open the gripper; C++ owns settling, deadlines, and final hold."""
        if self._home_q is None:
            raise ValueError("native_control.home_q is not configured")
        if not self._enabled:
            raise RuntimeError("Franka motion must be enabled before homing")

        def execute() -> dict[str, Any]:
            state = self._bridge_runtime_state()
            if state is None:
                raise RuntimeError("pi0.5 bridge state is unavailable")
            result = self._execute_task(
                q_target=self._home_q.tolist(),
                gripper_width=float(state["gripper_width"]),
                motion_profile="home",
                timeout_s=self._home_timeout_s,
                progress_timeout_s=self._home_timeout_s,
                joint_tolerance=self._home_tolerance,
            )
            # The C++ home profile freezes the gripper; open it at the settled
            # home pose so dashboard homing ends with the gripper open.
            gripper_open = self._execute_task(
                q_target=self._home_q.tolist(),
                gripper_width=self._gripper_max_width,
            )
            return {
                "ok": True,
                "profile": "robolab_home",
                "target_q": self._home_q.tolist(),
                "gripper_width": self._gripper_max_width,
                **result,
                "gripper_open": gripper_open,
            }

        return self._run_exclusive("home", execute)

    def close(self) -> None:
        """Release all bridge resources."""
        try:
            self.stop()
        except RuntimeError:
            pass

    def _require_motion_enabled(self) -> None:
        with self._lock:
            if not self._enabled:
                detail = f": {self._bridge_error}" if self._bridge_error else ""
                raise RuntimeError(
                    f"DROID action chunk was cancelled by disarm{detail}"
                )

    def read_state(self) -> dict[str, Any]:
        """Read FCI state only while the bridge does not own the robot."""
        with self._lock:
            if self._bridge_process is not None:
                raise ValueError("pi0.5 bridge owns FCI; use its state endpoint")
        return json.loads(
            subprocess.check_output([str(self.reader), self.ip], text=True, timeout=10)
        )

    def _bridge_runtime_state(self) -> dict[str, Any] | None:
        client = self._bridge_client
        process = self._bridge_process
        if client is None or process is None or process.poll() is not None:
            return None
        state = client.state()
        with self._target_lock:
            self._latest_bridge_state = dict(state)
        self._validate_bridge_feedback(state)
        return state

    def _runtime_state(self) -> dict[str, Any]:
        state = self._bridge_runtime_state()
        return state if state is not None else self.read_state()

    @staticmethod
    def matrix(state: dict[str, Any]) -> np.ndarray:
        """Decode the libfranka O_T_EE column-major transform."""
        return np.asarray(state["O_T_EE"], float).reshape(4, 4, order="F")

    def camera_frame(self, role: str = "wrist") -> tuple[bytes, dict[str, Any]]:
        """Validate one configured camera and return its fresh lossless frame."""
        if role not in self.camera_urls:
            raise ValueError(f"Camera role {role!r} is not configured")
        device_name = self._camera_roles.get(role)
        if device_name is None:
            raise ValueError(
                f"Camera role {role!r} has no configured device; add a fixed external camera"
            )
        with urllib.request.urlopen(self.camera_urls[role], timeout=3) as response:
            camera = json.load(response)
        expected = self._camera_serials[device_name]
        if (
            camera["serial"] != expected
            or not 0 <= time.time() - camera["host_received_s"] <= 0.5
        ):
            raise ValueError(f"Camera identity or freshness mismatch for {role}")
        if role in self._camera_calibrations:
            calibration = self._camera_calibrations[role]
            validate_camera_contract(camera, calibration)
            camera["depth_offset_m"] = calibration["depth_offset_m"]
        return base64.b64decode(camera["png_b64"], validate=True), camera

    def get_env_meta(self) -> dict[str, Any]:
        """Describe the fixed pi0.5-DROID action and camera contract."""
        return {
            "ok": True,
            "task_session_version": 1,
            "policy_session_version": 1,
            "backend": "pi05_droid",
            "reset_moves_robot": False,
            "action_dim": 8,
            "action_scale": [1] * 8,
            "use_relative_frame": False,
            "tcp_workspace_limits_enabled": self._enforce_tcp_limits,
            "droid_action_contract": {
                **self._droid_actions.metadata(),
                "execution_owner": "cpp_task_executor",
                "bridge_command_hz": None,
                "status_poll_hz": 10.0,
                "session_heartbeat_hz": 5.0,
            },
            "capabilities": [
                "observe",
                "move_delta",
                "rotate_delta",
                "set_gripper",
                "chunk_step",
            ],
            **self.control_status(),
        }

    def reset(self) -> dict[str, Any]:
        """Begin a task by observing; never move to a reset pose."""
        self.stop()
        return {
            "ok": True,
            "robot_state": self.get_robot_state(),
            "info": {"reset_moves_robot": False},
        }

    def get_robot_state(self) -> dict[str, Any]:
        """Return TCP, joints, gripper and controller state from the FCI owner."""
        state = self._runtime_state()
        matrix = self.matrix(state)
        pose = np.r_[matrix[:3, 3], Rotation.from_matrix(matrix[:3, :3]).as_quat()]
        driver_state = dict(state)
        if "gripper_width" in state:
            driver_state["gripper_position"] = self._normalized_gripper(state)
        return {
            "raw_base_state": {
                "tcp_pose": pose.tolist(),
                "q": list(state["q"]),
                "dq": list(state["dq"]),
                "tcp_pose_frame": "franka_base",
                "driver_state": driver_state,
            },
            "action_dim": 8,
            "action_scale": [1] * 8,
            "use_relative_frame": False,
            "control": self.control_status(),
        }

    def _normalized_gripper(self, state: dict[str, Any]) -> float:
        width = float(state.get("gripper_width", self._gripper_max_width))
        return float(np.clip(1.0 - width / self._gripper_max_width, 0.0, 1.0))

    def get_wrist_observation(self) -> dict[str, Any]:
        """Read wrist RGB and TCP/gripper feedback without a fixed camera."""
        import io

        from PIL import Image

        wrist_png, _ = self.camera_frame("wrist")
        state = self._bridge_runtime_state()
        if state is None:
            raise RuntimeError("RoboLab bridge gripper feedback is unavailable")
        tcp = self.matrix(state)
        with Image.open(io.BytesIO(wrist_png)) as image:
            wrist = np.array(image.convert("RGB"))
        return {
            "wrist_images": wrist,
            "tcp_pose": np.r_[
                tcp[:3, 3], Rotation.from_matrix(tcp[:3, :3]).as_quat()
            ].tolist(),
            "gripper_width_m": float(state["gripper_width"]),
        }

    def get_observation(self) -> dict[str, Any]:
        """Return aligned RGB-D views and DROID state."""
        import io

        from PIL import Image

        wrist_png, wrist_camera = self.camera_frame("wrist")
        observation: dict[str, Any] = {
            "main_images": np.asarray(Image.open(io.BytesIO(wrist_png)).convert("RGB")),
            "main_depths": self._decode_depth_m(wrist_camera),
        }
        if "external" in self.camera_urls and self._camera_roles["external"]:
            external_png, external_camera = self.camera_frame("external")
            observation["main_images"] = np.asarray(
                Image.open(io.BytesIO(external_png)).convert("RGB")
            )
            observation["main_depths"] = self._decode_depth_m(external_camera)
            observation["wrist_images"] = np.asarray(
                Image.open(io.BytesIO(wrist_png)).convert("RGB")
            )
            observation["wrist_depths"] = self._decode_depth_m(wrist_camera)
        state = self._runtime_state()
        observation["states"] = np.r_[
            np.asarray(state["q"], dtype=np.float32),
            np.float32(self._normalized_gripper(state)),
        ]
        return observation

    @staticmethod
    def _decode_depth_m(camera: dict[str, Any]) -> np.ndarray:
        """Decode one color-aligned uint16 PNG depth image into meters."""
        import io

        from PIL import Image

        if camera.get("depth_aligned_to_color") is not True:
            raise ValueError("Camera depth is not aligned to its color frame")
        scale = float(camera.get("depth_scale", 0))
        if not np.isfinite(scale) or scale <= 0:
            raise ValueError("Camera depth_scale must be positive and finite")
        encoded = camera.get("depth_png_b64")
        if not isinstance(encoded, str) or not encoded:
            raise ValueError("Camera did not provide depth_png_b64")
        raw = base64.b64decode(encoded, validate=True)
        depth = np.asarray(Image.open(io.BytesIO(raw)), dtype=np.float32)
        expected = (int(camera["height"]), int(camera["width"]))
        if depth.shape != expected:
            raise ValueError(
                f"Aligned depth shape mismatch: expected {expected}, got {depth.shape}"
            )
        valid = depth > 0
        depth *= scale
        offset = float(camera.get("depth_offset_m", 0.0))
        if not np.isfinite(offset) or abs(offset) > 0.1:
            raise ValueError("Camera depth_offset_m must be finite and bounded")
        depth[valid] += offset
        depth[(~np.isfinite(depth)) | (depth <= 0)] = 0
        return depth

    def get_camera_meta(self) -> dict[str, Any]:
        """Describe configured color streams and aligned depth."""
        cameras: dict[str, Any] = {}
        observation_map: dict[str, str] = {}
        for role in self.camera_urls:
            if role not in self._camera_roles or self._camera_roles[role] is None:
                continue
            _, camera = self.camera_frame(role)
            device_name = self._camera_roles[role]
            assert device_name is not None
            intrinsic = camera["K"]
            calibration = self._camera_calibrations.get(role)
            if calibration:
                validate_camera_contract(camera, calibration)
            cameras[device_name] = {
                "name": device_name,
                "serial_number": self._camera_serials[device_name],
                "camera_type": str(
                    self.config["cameras"]["devices"][device_name].get(
                        "type", "realsense"
                    )
                ),
                "raw_resolution": [camera["width"], camera["height"]],
                "output_resolution": [camera["width"], camera["height"]],
                "crop_bounds_xyxy": [0, 0, camera["width"], camera["height"]],
                "crop_region": None,
                "intrinsic_K": intrinsic,
                "intrinsics_pixel_transform": camera.get(
                    "intrinsics_pixel_transform", "identity"
                ),
                "raw_color_intrinsics": {
                    "fx": intrinsic[0][0],
                    "fy": intrinsic[1][1],
                    "ppx": intrinsic[0][2],
                    "ppy": intrinsic[1][2],
                    "width": camera["width"],
                    "height": camera["height"],
                    "distortion_model": camera["distortion_model"],
                    "coeffs": camera["distortion"],
                },
                "depth_enabled": bool(camera.get("depth_png_b64")),
                "depth_aligned_to_color": camera.get("depth_aligned_to_color") is True,
                "depth_scale": camera.get("depth_scale"),
                "depth_offset_m": calibration["depth_offset_m"] if calibration else 0.0,
                "extrinsic_cam2base": calibration["matrix"].tolist()
                if calibration and role == "external"
                else None,
                "extrinsic_cam2ee": calibration["matrix"].tolist()
                if calibration and role == "wrist"
                else None,
                "calibration_source": calibration["source"] if calibration else None,
                "optical_frame": camera.get("optical_frame"),
                "rotate_deg": camera.get("rotate_deg", 0),
            }
            observation_map["main" if role == "external" else role] = device_name
        return {"observation_camera_map": observation_map, "cameras": cameras}

    @staticmethod
    def _finite_vec3(value: Any, *, name: str) -> np.ndarray:
        vector = np.asarray(value, dtype=float)
        if vector.shape != (3,) or not np.isfinite(vector).all():
            raise ValueError(f"{name} must be a finite three-vector")
        return vector

    @staticmethod
    def _jacobian(state: dict[str, Any]) -> np.ndarray:
        raw = np.asarray(state.get("O_J_EE"), dtype=float)
        if raw.shape != (42,) or not np.isfinite(raw).all():
            raise RuntimeError("pi0.5 bridge did not provide a valid 6x7 Jacobian")
        # libfranka stores the 6x7 Jacobian column-major.
        return raw.reshape(6, 7, order="F")

    def _pose6(self, state: dict[str, Any]) -> np.ndarray:
        matrix = self.matrix(state)
        return np.r_[
            matrix[:3, 3], Rotation.from_matrix(matrix[:3, :3]).as_euler("xyz")
        ]

    def _check_workspace_target(self, target: np.ndarray) -> None:
        pose = np.r_[
            target[:3, 3],
            Rotation.from_matrix(target[:3, :3]).as_euler("xyz"),
        ]
        if not np.isfinite(pose).all():
            raise ValueError("Cartesian target must contain finite values")
        if not self._enforce_tcp_limits:
            return
        if np.any(pose[:3] < self._workspace_min[:3]) or np.any(
            pose[:3] > self._workspace_max[:3]
        ):
            raise ValueError("Cartesian target exceeds configured workspace")
        # Rotation.as_euler returns principal angles. Bounds may instead span
        # +pi (e.g. [2.87, 3.37]); test equivalent 2*pi turns without widening them.
        lower, upper = self._workspace_min[3:], self._workspace_max[3:]
        first_turn = np.ceil((lower - pose[3:]) / (2 * np.pi))
        last_turn = np.floor((upper - pose[3:]) / (2 * np.pi))
        if np.any(first_turn > last_turn):
            raise ValueError("Cartesian target exceeds configured workspace")

    def _cartesian_joint_delta(
        self, state: dict[str, Any], cartesian_delta: np.ndarray
    ) -> np.ndarray:
        jacobian = self._jacobian(state)
        damping = self._cartesian_damping
        system = jacobian @ jacobian.T + np.eye(6) * damping**2
        dq = jacobian.T @ np.linalg.solve(system, cartesian_delta)
        limit = self._joint_delta_scale
        scale = max(1.0, float(np.max(np.abs(dq) / limit)))
        return dq / scale

    def _plan_cartesian_target(
        self, state: dict[str, Any], target: np.ndarray
    ) -> dict[str, Any]:
        """Use the original RoboLab latched-target controller, without hardware I/O."""
        executable = self._root_path(
            self.settings.get(
                "cartesian_planner", "build/pi05_control/robolab_cartesian_plan"
            )
        )
        if not executable.is_file():
            raise RuntimeError(f"RoboLab Cartesian planner is not built: {executable}")
        request = {
            "q_seed": list(state["q"]),
            "seed_pose": list(state["O_T_EE"]),
            "seed_jacobian": self._jacobian(state).flatten(order="F").tolist(),
            "target_pose": target.flatten(order="F").tolist(),
            "joint_lower": self._joint_lower.tolist(),
            "joint_upper": self._joint_upper.tolist(),
            "max_dq": self._joint_delta_scale.tolist(),
            "damping": self._cartesian_damping,
        }
        completed = subprocess.run(
            [str(executable)],
            input=json.dumps(request, allow_nan=False),
            text=True,
            capture_output=True,
            timeout=2,
            check=False,
        )
        if completed.returncode:
            detail = completed.stderr.strip()
            # An older planner binary can remain until the local build is updated.
            if detail == "Cartesian plan exceeds 0.05 rad seed envelope":
                raise CartesianPlanRejected(
                    f"RoboLab Cartesian planning rejected before motion: {detail}; "
                    "request a smaller Cartesian increment"
                )
            raise RuntimeError(f"RoboLab Cartesian planning failed: {detail}")
        plan = json.loads(completed.stdout)
        q_target = np.asarray(plan.get("q_target"), dtype=float)
        if (
            plan.get("ok") is not True
            or q_target.shape != (7,)
            or not np.isfinite(q_target).all()
            or np.any(q_target < self._joint_lower)
            or np.any(q_target > self._joint_upper)
        ):
            raise RuntimeError(
                "RoboLab Cartesian planner returned an invalid joint target"
            )
        poses = plan.get("planned_poses")
        if not isinstance(poses, list) or not poses:
            raise RuntimeError("RoboLab Cartesian planner did not provide its path")
        for raw_pose in poses:
            pose = np.asarray(raw_pose, dtype=float)
            if pose.shape != (16,) or not np.isfinite(pose).all():
                raise RuntimeError("RoboLab Cartesian planner returned an invalid pose")
            self._check_workspace_target(pose.reshape(4, 4, order="F"))
        return plan

    def _execute_task(self, **payload: Any) -> dict[str, Any]:
        """Submit once, then consume terminal status without driving references."""
        self._require_motion_enabled()
        payload.setdefault("timeout_s", self._primitive_timeout_s)
        # Timed blocks use the row deadlines, not fixed-goal progress checks.
        if "actions" not in payload:
            payload.setdefault("progress_timeout_s", self._cartesian_progress_timeout_s)
        payload.setdefault("gripper_tolerance", self._gripper_tolerance)
        with self._target_condition:
            if self._pending_task is not None:
                raise RuntimeError("another task is pending")
            self._target_revision += 1
            revision = self._target_revision
            self._pending_task = payload
            self._tracking_requested = True
            deadline = time.monotonic() + float(payload["timeout_s"]) + 2.0
            while self._task_result_revision < revision:
                self._require_motion_enabled()
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("bridge task result timed out")
                self._target_condition.wait(min(remaining, 0.2))
            result = dict(self._task_result or {})
            self._tracking_requested = False
        if result.get("status") == "cancelled":
            raise TaskCancelled("Franka task cancelled; arm and gripper held")
        if result.get("status") != "succeeded":
            raise RuntimeError(f"Franka task did not succeed: {result}")
        return result

    def _servo_pose(
        self,
        target: np.ndarray,
        *,
        seed: dict[str, Any] | None = None,
        gripper_width: float | None = None,
    ) -> dict[str, Any]:
        if seed is None:
            seed = self._bridge_runtime_state()
        if seed is None:
            raise RuntimeError("pi0.5 bridge state is unavailable")
        plan = self._plan_cartesian_target(seed, target)
        result = self._execute_task(
            q_target=plan["q_target"],
            gripper_width=(
                float(seed["gripper_width"]) if gripper_width is None else gripper_width
            ),
            target_pose=target.flatten(order="F").tolist(),
            translation_tolerance=self._translation_tolerance,
            rotation_tolerance=self._rotation_tolerance,
        )
        return {
            "planner": "robolab_latched_target",
            "planning_steps": plan["steps"],
            "q_target": plan["q_target"],
            **result,
        }

    def _set_targets(self, q_target: np.ndarray, width: float) -> int:
        q_target = np.asarray(q_target, dtype=float)
        if q_target.shape != (7,) or not np.isfinite(q_target).all():
            raise ValueError("joint target must contain seven finite values")
        if np.any(q_target < self._joint_lower) or np.any(q_target > self._joint_upper):
            raise ValueError("joint target exceeds configured soft limits")
        if not np.isfinite(width) or not 0 <= width <= self._gripper_max_width:
            raise ValueError("gripper target is outside the configured range")
        with self._target_condition:
            self._target_revision += 1
            self._pending_task = {
                "q_target": q_target.tolist(),
                "gripper_width": float(width),
                "replaceable": True,
                "duration_s": 0.2,
            }
            self._target_q = q_target.copy()
            self._target_width = float(width)
            self._tracking_requested = True
            self._target_condition.notify_all()
            return self._target_revision

    def _wait_target_ack(
        self, revision: int, *, timeout_s: float = 0.3
    ) -> dict[str, Any]:
        """Wait until the command thread confirms one queued stream target."""
        if timeout_s <= 0 or not np.isfinite(timeout_s):
            raise ValueError("target acknowledgement timeout must be positive")
        deadline = time.monotonic() + timeout_s
        with self._target_condition:
            while self._acknowledged_revision < revision:
                if not self._enabled:
                    detail = f": {self._bridge_error}" if self._bridge_error else ""
                    raise RuntimeError(f"Franka stream control stopped{detail}")
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError(
                        "pi0.5 bridge did not acknowledge the stream target"
                    )
                self._target_condition.wait(remaining)
            audit = self._last_command_audit
            if audit is None or int(audit.get("target_revision", -1)) < revision:
                raise RuntimeError("pi0.5 bridge acknowledgement audit is unavailable")
            return dict(audit)

    def begin_stream_control(self, owner: str) -> dict[str, Any]:
        """Reserve the sole motion stream for an operator-controlled session."""
        if not isinstance(owner, str) or not owner.strip():
            raise ValueError("stream owner must be a nonempty string")
        self._require_motion_enabled()
        with self._lock:
            if self._chunk_active or self._upstream_owner is not None:
                raise ValueError("Another Franka control operation is already running")
            self._chunk_active = True
            self._stream_owner = owner
        try:
            state = self._bridge_runtime_state()
            if state is None:
                raise RuntimeError("pi0.5 bridge state is unavailable")
            revision = self._set_targets(
                np.asarray(state["q"], dtype=float), float(state["gripper_width"])
            )
            audit = self._wait_target_ack(revision)
            return {"ok": True, "owner": owner, "bridge_ack": audit}
        except BaseException:
            with self._lock:
                self._chunk_active = False
                self._stream_owner = None
            raise

    def stream_pose_target(
        self,
        owner: str,
        target_pose: Any,
        gripper_width: float,
        *,
        max_translation_step_m: float,
        max_rotation_step_rad: float,
        ack_timeout_s: float = 0.3,
    ) -> dict[str, Any]:
        """Queue one bounded Cartesian teleop target and wait for bridge ACK."""
        self._require_motion_enabled()
        with self._lock:
            if not self._chunk_active or self._stream_owner != owner:
                raise ValueError("Franka stream control is not owned by this session")
        target = np.asarray(target_pose, dtype=float)
        if target.shape != (4, 4) or not np.isfinite(target).all():
            raise ValueError("teleop target pose must be a finite 4x4 matrix")
        rotation = target[:3, :3]
        if (
            not np.allclose(target[3], [0, 0, 0, 1], atol=1e-6, rtol=0)
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5, rtol=0)
            or not np.isclose(np.linalg.det(rotation), 1, atol=1e-5, rtol=0)
        ):
            raise ValueError("teleop target pose must be a rigid transform")
        if (
            not np.isfinite(max_translation_step_m)
            or not 0 < max_translation_step_m <= self._max_translation_step
            or not np.isfinite(max_rotation_step_rad)
            or not 0 < max_rotation_step_rad <= self._max_rotation_step
        ):
            raise ValueError("teleop step limits exceed the configured native limits")
        self._check_workspace_target(target)
        state = self._bridge_runtime_state()
        if state is None:
            raise RuntimeError("pi0.5 bridge state is unavailable")
        current = self.matrix(state)
        translation = target[:3, 3] - current[:3, 3]
        translation_norm = float(np.linalg.norm(translation))
        if translation_norm > max_translation_step_m:
            translation *= max_translation_step_m / translation_norm
        rotation_delta = (
            Rotation.from_matrix(target[:3, :3])
            * Rotation.from_matrix(current[:3, :3]).inv()
        ).as_rotvec()
        rotation_norm = float(np.linalg.norm(rotation_delta))
        if rotation_norm > max_rotation_step_rad:
            rotation_delta *= max_rotation_step_rad / rotation_norm
        cartesian_delta = np.r_[translation, rotation_delta]
        measured_q = np.asarray(state["q"], dtype=float)
        q_target = measured_q + self._cartesian_joint_delta(state, cartesian_delta)
        q_target = np.clip(q_target, self._joint_lower, self._joint_upper)
        revision = self._set_targets(q_target, float(gripper_width))
        audit = self._wait_target_ack(revision, timeout_s=ack_timeout_s)
        return {
            "ok": True,
            "q": measured_q,
            "q_target": q_target,
            "gripper_width": float(state["gripper_width"]),
            "gripper_command_width": float(gripper_width),
            "state": state,
            "bridge_ack": audit,
        }

    def hold_stream_control(
        self, owner: str, *, ack_timeout_s: float = 0.3
    ) -> dict[str, Any]:
        """Latch the measured robot state while retaining stream ownership."""
        self._require_motion_enabled()
        with self._lock:
            if not self._chunk_active or self._stream_owner != owner:
                raise ValueError("Franka stream control is not owned by this session")
        state = self._bridge_runtime_state()
        if state is None:
            raise RuntimeError("pi0.5 bridge state is unavailable")
        with self._target_condition:
            self._target_revision += 1
            revision = self._target_revision
            self._cancel_requested.set()
            deadline = time.monotonic() + 2.0 + ack_timeout_s
            while self._task_result_revision < revision:
                self._require_motion_enabled()
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("executor did not confirm cancellation hold")
                self._target_condition.wait(min(remaining, 0.1))
            result = dict(self._task_result or {})
        if result.get("status") != "cancelled":
            raise RuntimeError(f"executor did not hold: {result}")
        return {"ok": True, "state": state, "bridge_ack": {"bridge_reply": result}}

    def end_stream_control(self, owner: str) -> dict[str, Any]:
        """Release stream ownership after commanding a measured-state hold."""
        try:
            if self._enabled:
                self.hold_stream_control(owner)
        finally:
            with self._lock:
                if self._stream_owner not in (None, owner):
                    raise ValueError(
                        "Franka stream control is owned by another session"
                    )
                self._stream_owner = None
                self._chunk_active = False
        return self.control_status()

    def _run_exclusive(self, operation: str, callback) -> dict[str, Any]:
        self._require_motion_enabled()
        with self._lock:
            if self._policy_session:
                raise RuntimeError("finish or stop the DROID policy before primitives")
            if self._chunk_active:
                raise ValueError("Another Franka control operation is already running")
            self._chunk_active = True
        with self._target_lock:
            initial_revision = self._target_revision
        try:
            result = callback()
            with self._lock:
                self._last_result = {"ok": True, "operation": operation}
            return result
        except TaskCancelled:
            raise
        except CartesianPlanRejected as exc:
            # Only retain an existing verified hold when no new target was sent.
            # Runtime failures, stale feedback, or existing tracking still stop.
            try:
                self._require_motion_enabled()
                state = self._bridge_runtime_state()
                with self._target_lock:
                    unchanged = (
                        self._target_revision == initial_revision
                        and not self._tracking_requested
                        and not self._home_requested
                    )
                preserve_hold = (
                    unchanged
                    and state is not None
                    and state.get("holding") is True
                    and state.get("hold_ready") is True
                )
            except Exception:
                preserve_hold = False
            if not preserve_hold:
                self.stop()
            with self._lock:
                self._last_result = {
                    "ok": False,
                    "operation": operation,
                    "code": "cartesian_plan_rejected",
                    "error": str(exc),
                    "hold_preserved": preserve_hold,
                }
            raise
        except BaseException:
            self.stop()
            raise
        finally:
            with self._lock:
                self._chunk_active = False

    def move_delta(self, delta_xyz: Any) -> dict[str, Any]:
        """Move the TCP through the sole pi05 bridge command stream."""
        delta = self._finite_vec3(delta_xyz, name="delta_xyz")

        def execute() -> dict[str, Any]:
            state = self._bridge_runtime_state()
            if state is None:
                raise RuntimeError("pi0.5 bridge state is unavailable")
            pose = self._pose6(state)
            target_pose = pose.copy()
            target_pose[:3] += delta
            target = self.matrix(state).copy()
            target[:3, 3] = target_pose[:3]
            self._check_workspace_target(target)
            convergence = self._servo_pose(target)
            return {
                "ok": True,
                "primitive": "move_delta",
                "delta_xyz": delta.tolist(),
                "execution": "pi05_franka_bridge",
                **convergence,
            }

        return self._run_exclusive("move_delta", execute)

    def rotate_delta(self, delta_rpy: Any) -> dict[str, Any]:
        """Rotate the TCP through the sole pi05 bridge command stream."""
        delta = self._finite_vec3(delta_rpy, name="delta_rpy")

        def execute() -> dict[str, Any]:
            state = self._bridge_runtime_state()
            if state is None:
                raise RuntimeError("pi0.5 bridge state is unavailable")
            target = self.matrix(state).copy()
            target[:3, :3] = (
                Rotation.from_euler("xyz", delta) * Rotation.from_matrix(target[:3, :3])
            ).as_matrix()
            self._check_workspace_target(target)
            convergence = self._servo_pose(target)
            return {
                "ok": True,
                "primitive": "rotate_delta",
                "delta_rpy": delta.tolist(),
                "execution": "pi05_franka_bridge",
                **convergence,
            }

        return self._run_exclusive("rotate_delta", execute)

    def move_pose_delta(
        self, delta_xyz: Any, delta_rotvec: Any, *, gripper_open: bool | None = None
    ) -> dict[str, Any]:
        """Plan one combined base-frame TCP increment and optional gripper target."""
        translation = self._finite_vec3(delta_xyz, name="delta_xyz")
        rotation = Rotation.from_rotvec(
            self._finite_vec3(delta_rotvec, name="delta_rotvec")
        )
        if gripper_open is not None and type(gripper_open) is not bool:
            raise ValueError("gripper_open must be a boolean or null")

        def execute() -> dict[str, Any]:
            seed = self._bridge_runtime_state()
            if seed is None:
                raise RuntimeError("RoboLab bridge state is unavailable")
            target = self.matrix(seed).copy()
            target[:3, 3] += translation
            target[:3, :3] = rotation.as_matrix() @ target[:3, :3]
            self._check_workspace_target(target)
            width = None
            if gripper_open is not None:
                width = self._gripper_max_width if gripper_open else 0.0
            result = self._servo_pose(target, seed=seed, gripper_width=width)
            observed = self._bridge_runtime_state()
            if observed is None:
                raise RuntimeError("RoboLab bridge pose feedback is unavailable")
            return {
                "ok": True,
                **result,
                "target_pose": target.flatten(order="F").tolist(),
                "observed_pose": observed["O_T_EE"],
                "gripper_width_m": observed["gripper_width"],
            }

        return self._run_exclusive("move_pose_delta", execute)

    def set_gripper(self, *, open: bool) -> dict[str, Any]:
        """Command Robotiq through the same bridge session as arm motion."""
        if type(open) is not bool:
            raise ValueError("open must be a boolean")

        def execute() -> dict[str, Any]:
            state = self._bridge_runtime_state()
            if state is None:
                raise RuntimeError("pi0.5 bridge state is unavailable")
            width = self._gripper_max_width if open else 0.0
            convergence = self._execute_task(
                q_target=list(state["q"]), gripper_width=width
            )
            return {
                "ok": True,
                "primitive": "set_gripper",
                "open": open,
                "target_width": width,
                "execution": "pi05_franka_bridge",
                **convergence,
            }

        return self._run_exclusive("set_gripper", execute)

    def _execute_policy_block(
        self, prepare: Callable[[], np.ndarray]
    ) -> dict[str, Any]:
        """Run one timed joint block under the existing native policy lease."""
        self._require_motion_enabled()
        with self._lock:
            if self._chunk_active:
                raise ValueError("Another Franka control operation is already running")
            if self._policy_finished or self._policy_cancelled:
                raise RuntimeError(
                    "DROID policy session has finished or been cancelled"
                )
            policy_session = self._policy_session
            if policy_session:
                self.validate_task_session(self._upstream_owner)
            self._chunk_active = True
        try:
            actions = prepare()
            with self._lock:
                self._require_motion_enabled()
                # A cancel or expired lease during IK must not dispatch a block.
                if self._policy_cancelled or self._policy_session != policy_session:
                    raise TaskCancelled(
                        "Franka policy cancelled before block submission"
                    )
                if policy_session:
                    self.validate_task_session(self._upstream_owner)
                self._policy_wait_started = None
            return self._execute_task(
                actions=actions.tolist(),
                policy_session=policy_session,
                reference_lead_rad=self._droid_actions.reference_lead_rad,
                policy_wait_timeout_s=self._droid_actions.policy_wait_timeout_s,
            )
        except TaskCancelled:
            raise
        except BaseException:
            self.stop()
            raise
        finally:
            with self._lock:
                self._chunk_active = False
                if self._policy_session and self._enabled:
                    self._policy_wait_started = time.monotonic()

    def _plan_smolvla_block(
        self, actions: np.ndarray, seed: dict[str, Any]
    ) -> np.ndarray:
        """Solve relative TCP rows at one measured seed outside the RT callback."""
        measured_q = np.asarray(seed["q"], dtype=float)
        initial = self.matrix(seed)
        # Zero OSC gripper intent carries the previous binary target. Seed it
        # from the nearer endpoint because the joint block has no width channel.
        close = seed["gripper_width"] < self._gripper_max_width / 2
        encoded = np.empty((len(actions), 8), dtype=float)
        for i, row in enumerate(actions):
            translation, rotation, opened = decode_libero_action(row)
            target = initial.copy()
            target[:3, 3] += translation
            target[:3, :3] = (
                Rotation.from_rotvec(rotation).as_matrix() @ initial[:3, :3]
            )
            self._check_workspace_target(target)
            plan = self._plan_cartesian_target(seed, target)
            # The native executor clips this normalized delta and re-anchors it
            # to the measured q at the row's own 15 Hz tick, not to this seed.
            encoded[i, :7] = (np.asarray(plan["q_target"]) - measured_q) / (
                self._droid_actions.delta_limit
            )
            if opened is not None:
                close = not opened
            encoded[i, 7] = float(close)
        return encoded

    def smolvla_chunk_step(self, actions: Any) -> dict[str, Any]:
        """Run a LIBERO OSC prefix through RoboLab IK and the 15 Hz joint executor."""
        action_array = np.asarray(actions, dtype=np.float32)
        if action_array.ndim != 2 or action_array.shape[1] != 7:
            raise ValueError("SmolVLA LIBERO action chunk must have shape [chunk, 7]")
        if not 1 <= action_array.shape[0] <= 64 or not np.isfinite(action_array).all():
            raise ValueError("SmolVLA LIBERO requires 1 to 64 finite action rows")
        prefix = action_array[: self._droid_actions.execution_horizon]

        def prepare() -> np.ndarray:
            seed = self._bridge_runtime_state()
            if seed is None:
                raise RuntimeError("RoboLab bridge state is unavailable for SmolVLA IK")
            return self._plan_smolvla_block(prefix, seed)

        execution = self._execute_policy_block(prepare)
        observed = self._bridge_runtime_state()
        if observed is None:
            raise RuntimeError("RoboLab bridge pose feedback is unavailable")
        with self._lock:
            self._last_result = {
                "ok": True,
                "actions_executed": execution["actions_executed"],
            }
        return {
            "ok": True,
            "actions_executed": execution["actions_executed"],
            "actions_requested": len(action_array),
            "osc_actions": prefix.tolist(),
            "execution": execution,
            "observed_pose": observed["O_T_EE"],
            "gripper_width_m": observed["gripper_width"],
        }

    def chunk_step(self, actions: Any, **kwargs: Any) -> dict[str, Any]:
        """Execute the configured prefix (eight actions by default), then re-observe."""
        del kwargs
        action_array = np.asarray(actions, dtype=np.float32)
        if action_array.ndim != 2 or action_array.shape[1] != 8:
            raise ValueError("DROID action chunk must have shape [chunk, 8]")
        if not np.isfinite(action_array).all():
            raise ValueError("DROID action chunk must contain only finite values")
        if not 1 <= action_array.shape[0] <= 64:
            raise ValueError("DROID action chunk length must be between 1 and 64")
        executed_actions = action_array[: self._droid_actions.execution_horizon]
        execution = self._execute_policy_block(lambda: executed_actions)
        observation = self.get_observation()
        result = {
            "ok": True,
            "actions_executed": int(executed_actions.shape[0]),
            "actions_predicted": int(action_array.shape[0]),
            "droid_action_contract": {
                **self._droid_actions.metadata(),
                "execution_owner": "cpp_task_executor",
                "bridge_command_hz": None,
                "status_poll_hz": 10.0,
                "session_heartbeat_hz": 5.0,
            },
            "action_dim": 8,
            "execution": execution,
            "observation": observation,
            "terminated": False,
            "truncated": False,
        }
        with self._lock:
            self._last_result = {
                "ok": True,
                "actions_executed": int(executed_actions.shape[0]),
            }
        return result
