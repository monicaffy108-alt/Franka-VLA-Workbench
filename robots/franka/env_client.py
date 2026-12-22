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

"""Franka env client forwarding explicit methods over an RPC transport."""

from __future__ import annotations

import threading
import uuid
from contextlib import contextmanager
from typing import Any

import numpy as np

from rpent.robots.components.env_client_base import BaseEnvClient
from rpent.utils.rpc import RpcClient


class FrankaEnvClient(BaseEnvClient):
    """Remote client for the RLinf and pi0.5-DROID Franka environments."""

    _TIMEOUT_S = {
        **BaseEnvClient._TIMEOUT_S,
        "default": 30.0,
        "env.reset": 180.0,
        "env.move_delta": 120.0,
        "env.rotate_delta": 120.0,
        "env.set_gripper": 120.0,
        "env.chunk_step": 300.0,
    }

    def __init__(
        self,
        client: RpcClient,
        *,
        reset_on_connect: bool = True,
        disarm_on_close: bool = True,
    ) -> None:
        self._client = client
        self._lease = threading.local()
        self._disarm_on_close = disarm_on_close
        self._last_states: np.ndarray | None = None
        self.meta = self._client.call(
            "env.get_env_meta", timeout_s=self._TIMEOUT_S["default"]
        )
        if reset_on_connect:
            self.reset()

    def close(self) -> None:
        """Release this task client; shared Dashboard control stays operator-owned."""
        if self._disarm_on_close and self.meta.get("backend") == "pi05_droid":
            self._client.call("env.stop", timeout_s=self._TIMEOUT_S["default"])

    def reset(self) -> dict[str, Any]:
        result = self._client.call("env.reset", timeout_s=self._TIMEOUT_S["env.reset"])
        self.last_obs = result
        self._remember_states(result.get("states"))
        return result

    def _remember_states(self, states: Any) -> None:
        if states is not None:
            self._last_states = states

    def get_robot_state(self) -> dict[str, Any]:
        robot_state = self._client.call(
            "env.get_robot_state", timeout_s=self._TIMEOUT_S["default"]
        )
        if self._last_states is not None:
            robot_state["wrapped_state_vector"] = self._last_states
        return robot_state

    def get_observation(self) -> dict[str, Any]:
        observation = self._client.call(
            "env.get_observation", timeout_s=self._TIMEOUT_S["default"]
        )
        if "states" not in observation and self._last_states is not None:
            observation["states"] = self._last_states
        self._remember_states(observation.get("states"))
        self.last_obs = observation
        return observation

    def get_wrist_observation(self) -> dict[str, Any]:
        """Read the native Env's single-camera policy observation."""
        return self._client.call(
            "env.get_wrist_observation", timeout_s=self._TIMEOUT_S["default"]
        )

    def get_camera_meta(self) -> dict[str, Any] | None:
        return self._client.call(
            "env.get_camera_meta",
            timeout_s=self._TIMEOUT_S["default"],
        )

    @contextmanager
    def motion_session(self, *, policy: bool = False):
        """Own one operation, including bounded inference waits between chunks."""
        if policy and (
            self.meta.get("task_session_version") != 1
            or self.meta.get("policy_session_version") != 1
        ):
            raise RuntimeError(
                "Native Env requires restart for bounded DROID policy sessions"
            )
        if self.meta.get("task_session_version") != 1:
            yield
            return
        if getattr(self._lease, "owner", None) is not None:
            raise RuntimeError("nested Franka motion sessions are not supported")
        owner = uuid.uuid4().hex
        acquire = {"owner": owner}
        if policy:
            acquire["policy"] = True
        self._client.call("env.task_session.acquire", kwargs=acquire, timeout_s=1.0)
        stopped = threading.Event()
        errors: list[Exception] = []
        self._lease.owner, self._lease.errors = owner, errors

        def renew() -> None:
            while not stopped.wait(0.4):
                try:
                    self._client.call(
                        "env.task_session.heartbeat",
                        kwargs={"owner": owner},
                        timeout_s=0.5,
                    )
                except Exception as exc:
                    errors.append(exc)
                    return  # No retries that could resurrect expired ownership.

        worker = threading.Thread(target=renew, name="franka-task-health", daemon=True)
        worker.start()
        failed = False
        try:
            yield
            if errors:
                raise RuntimeError("Franka task session heartbeat failed") from errors[
                    0
                ]
            if policy:
                result = self._client.call(
                    "env.policy_finish", kwargs={"_task_owner": owner}, timeout_s=5.0
                )
                if not result.get("ok") or result.get("status") != "held":
                    raise RuntimeError("Franka policy did not finish in confirmed hold")
        except BaseException:
            failed = True
            try:
                self._client.call("env.stop", timeout_s=1.0)
            except Exception:
                pass  # Independent lease/watchdog still stops an unreachable peer.
            raise
        finally:
            stopped.set()
            worker.join(timeout=1.0)
            self._lease.owner = None
            self._lease.errors = []
            try:
                self._client.call(
                    "env.task_session.release", kwargs={"owner": owner}, timeout_s=1.0
                )
            except Exception:
                # Never leave a live policy owner detached after ambiguous release.
                if policy:
                    try:
                        self._client.call("env.stop", timeout_s=1.0)
                    except Exception:
                        pass
                    if not failed:
                        raise

    def _motion_call(self, method: str, **kwargs: Any) -> dict[str, Any]:
        """Reuse an operation lease or acquire a single-command lease."""
        if self.meta.get("task_session_version") != 1:
            return self._client.call(method, **kwargs)
        owner = getattr(self._lease, "owner", None)
        if owner is None:
            with self.motion_session():
                return self._motion_call(method, **kwargs)
        if self._lease.errors:
            raise RuntimeError(
                "Franka task session heartbeat failed"
            ) from self._lease.errors[0]
        kwargs["kwargs"] = {**kwargs.get("kwargs", {}), "_task_owner": owner}
        result = self._client.call(method, **kwargs)
        if result.get("status") == "cancelled" or result.get("ok") is False:
            raise RuntimeError(
                result.get("error") or "Franka motion failed or cancelled"
            )
        return result

    def home(self) -> dict[str, Any]:
        """Run operator homing with the same independent task-owner lease."""
        return self._motion_call("env.home", timeout_s=120.0)

    def move_delta(self, delta_xyz: np.ndarray | list[float]) -> dict[str, Any]:
        result = self._motion_call(
            "env.move_delta",
            kwargs={"delta_xyz": np.asarray(delta_xyz, dtype=np.float32)},
            timeout_s=self._TIMEOUT_S["env.move_delta"],
        )
        self._remember_states(result.get("states"))
        return result

    def rotate_delta(self, delta_rpy: np.ndarray | list[float]) -> dict[str, Any]:
        result = self._motion_call(
            "env.rotate_delta",
            kwargs={"delta_rpy": np.asarray(delta_rpy, dtype=np.float32)},
            timeout_s=self._TIMEOUT_S["env.rotate_delta"],
        )
        self._remember_states(result.get("states"))
        return result

    def move_pose_delta(
        self,
        delta_xyz: np.ndarray,
        delta_rotvec: np.ndarray,
        *,
        gripper_open: bool | None = None,
    ) -> dict[str, Any]:
        """Submit one combined relative TCP and gripper goal via the native Env."""
        return self._motion_call(
            "env.move_pose_delta",
            kwargs={
                "delta_xyz": delta_xyz,
                "delta_rotvec": delta_rotvec,
                "gripper_open": gripper_open,
            },
            timeout_s=self._TIMEOUT_S["env.move_delta"],
        )

    def set_gripper(self, *, open: bool) -> dict[str, Any]:
        result = self._motion_call(
            "env.set_gripper",
            kwargs={"open": bool(open)},
            timeout_s=self._TIMEOUT_S["env.set_gripper"],
        )
        self._remember_states(result.get("states"))
        return result

    def smolvla_chunk_step(self, actions: np.ndarray) -> dict[str, Any]:
        """Submit a wrist-only SmolVLA block for native IK and timed execution."""
        return self._motion_call(
            "env.smolvla_chunk_step",
            kwargs={"actions": np.asarray(actions, dtype=np.float32)},
            timeout_s=self._TIMEOUT_S["env.chunk_step"],
        )

    def chunk_step(
        self,
        actions: np.ndarray,
        *,
        return_all_frames: bool = False,
    ) -> dict[str, Any]:
        result = self._motion_call(
            "env.chunk_step",
            kwargs={
                "actions": np.asarray(actions, dtype=np.float32),
                "return_all_frames": bool(return_all_frames),
            },
            timeout_s=self._TIMEOUT_S["env.chunk_step"],
        )
        observation = result.get("observation")
        if isinstance(observation, list) and observation:
            self._remember_states(observation[-1].get("states"))
        elif isinstance(observation, dict):
            self._remember_states(observation.get("states"))
        return result
