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

"""In-process dual-Panda MuJoCo backend for hardware-free commissioning."""

from __future__ import annotations

import threading
import time
import uuid
from pathlib import Path
from typing import Any

import numpy as np

PANDA_JOINT_LOWER = np.array(
    [-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973]
)
PANDA_JOINT_UPPER = np.array([2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973])


def find_panda_model_root(explicit: str | Path | None = None) -> Path:
    """Locate a MuJoCo Menagerie Franka Panda model already on the host."""
    candidates: list[Path] = []
    if explicit is not None:
        candidates.append(Path(explicit).expanduser())
    candidates.extend(
        [
            Path.home()
            / "gello_software/third_party/mujoco_menagerie/franka_emika_panda",
            Path(__file__).resolve().parents[4]
            / "third_party/gello_software/third_party/mujoco_menagerie/franka_emika_panda",
        ]
    )
    for candidate in candidates:
        if (candidate / "panda.xml").is_file() and (candidate / "assets").is_dir():
            return candidate.resolve()
    checked = ", ".join(str(candidate) for candidate in candidates)
    raise FileNotFoundError(
        "MuJoCo Menagerie Franka Panda model was not found; checked: " + checked
    )


class DualPandaMujoco:
    """One MuJoCo plant containing two upright Panda arms and Franka Hands."""

    def __init__(
        self,
        *,
        model_root: str | Path | None = None,
        base_separation_m: float = 0.8,
        initial_q: np.ndarray,
        timestep_s: float = 0.002,
    ) -> None:
        import mujoco
        from dm_control import mjcf

        if not 0.3 <= base_separation_m <= 1.5:
            raise ValueError("base_separation_m must be in [0.3, 1.5]")
        initial = np.asarray(initial_q, dtype=float)
        if initial.shape != (7,) or not np.isfinite(initial).all():
            raise ValueError("initial_q must contain seven finite values")
        if np.any(initial < PANDA_JOINT_LOWER) or np.any(initial > PANDA_JOINT_UPPER):
            raise ValueError("initial_q is outside Panda joint limits")
        root = find_panda_model_root(model_root)
        arena = mjcf.RootElement(model="dual_franka_gello")
        arena.compiler.angle = "radian"
        arena.option.timestep = float(timestep_s)
        arena.option.integrator = "implicitfast"

        arena.visual.headlight.diffuse = [0.65, 0.65, 0.65]
        arena.visual.headlight.ambient = [0.35, 0.35, 0.35]
        arena.visual.headlight.specular = [0.0, 0.0, 0.0]
        visual_global = getattr(arena.visual, "global")
        visual_global.azimuth = 135
        visual_global.elevation = -22

        arena.asset.add(
            "texture",
            name="floor_tex",
            type="2d",
            builtin="checker",
            rgb1=[0.19, 0.21, 0.23],
            rgb2=[0.11, 0.12, 0.13],
            width=512,
            height=512,
        )
        arena.asset.add(
            "material",
            name="floor_mat",
            texture="floor_tex",
            texrepeat=[4, 4],
            texuniform=True,
            reflectance=0.05,
        )
        arena.asset.add("material", name="table_mat", rgba=[0.55, 0.58, 0.60, 1])
        arena.asset.add("material", name="plate_mat", rgba=[0.12, 0.15, 0.18, 1])
        arena.asset.add("material", name="task_mat", rgba=[0.12, 0.32, 0.40, 1])

        arena.worldbody.add(
            "geom",
            name="floor",
            type="plane",
            size=[2.5, 2.5, 0.05],
            pos=[0, 0, -0.82],
            material="floor_mat",
        )
        arena.worldbody.add(
            "geom",
            name="tabletop",
            type="box",
            size=[0.75, 0.48, 0.025],
            pos=[0, 0, -0.035],
            material="table_mat",
            contype=1,
            conaffinity=1,
        )
        arena.worldbody.add(
            "geom",
            name="task_surface",
            type="box",
            size=[0.34, 0.19, 0.004],
            pos=[0, -0.17, -0.005],
            material="task_mat",
            contype=0,
            conaffinity=0,
        )
        for x in (-base_separation_m / 2.0, base_separation_m / 2.0):
            arena.worldbody.add(
                "geom",
                type="cylinder",
                size=[0.14, 0.012],
                pos=[x, 0.25, -0.002],
                material="plate_mat",
                contype=1,
                conaffinity=1,
            )

        for side, x in (
            ("left", -base_separation_m / 2.0),
            ("right", base_separation_m / 2.0),
        ):
            robot = mjcf.from_path(str(root / "panda.xml"))
            robot.model = side
            mount = arena.worldbody.add(
                "body",
                name=f"{side}_mount",
                pos=[x, 0.25, 0],
                euler=[0, 0, -np.pi / 2],
            )
            attachment = mount.add(
                "site", name=f"{side}_attachment", size=[0.001, 0.001, 0.001]
            )
            attachment.attach(robot)

        assets: dict[str, bytes] = {}
        for asset in arena.asset.all_children():
            if asset.tag == "mesh":
                assets[asset.file.get_vfs_filename()] = asset.file.contents
        self.model = mujoco.MjModel.from_xml_string(arena.to_xml_string(), assets)
        self.data = mujoco.MjData(self.model)
        self._mujoco = mujoco
        self._lock = threading.RLock()
        self._target = {"left": initial.copy(), "right": initial.copy()}
        self._reference = {"left": initial.copy(), "right": initial.copy()}
        self._gripper_width = {"left": 0.08, "right": 0.08}
        self._holding = {"left": True, "right": True}
        self._stopped = False
        self._state_sequence = 0
        self._last_state_s = time.monotonic()
        self._applied_pair_sequence = {"left": 0, "right": 0}
        self._controller_owner: dict[str, str | None] = {"left": None, "right": None}
        self._session = {"left": uuid.uuid4().hex, "right": uuid.uuid4().hex}
        self._command_sequence = {"left": 0, "right": 0}

        self._joint_qpos = {
            side: np.array(
                [
                    self._joint_qpos_address(f"{side}/joint{index}")
                    for index in range(1, 8)
                ],
                dtype=int,
            )
            for side in ("left", "right")
        }
        self._joint_dof = {
            side: np.array(
                [
                    self._joint_dof_address(f"{side}/joint{index}")
                    for index in range(1, 8)
                ],
                dtype=int,
            )
            for side in ("left", "right")
        }
        self._finger_qpos = {
            side: np.array(
                [
                    self._joint_qpos_address(f"{side}/finger_joint1"),
                    self._joint_qpos_address(f"{side}/finger_joint2"),
                ],
                dtype=int,
            )
            for side in ("left", "right")
        }
        self._arm_actuators = {
            side: np.array(
                [self._actuator_id(f"{side}/actuator{index}") for index in range(1, 8)],
                dtype=int,
            )
            for side in ("left", "right")
        }
        self._hand_actuator = {
            side: self._actuator_id(f"{side}/actuator8") for side in ("left", "right")
        }

        for side in ("left", "right"):
            self.data.qpos[self._joint_qpos[side]] = initial
            self.data.qpos[self._finger_qpos[side]] = 0.04
            self.data.ctrl[self._arm_actuators[side]] = initial
            self.data.ctrl[self._hand_actuator[side]] = 255.0
        mujoco.mj_forward(self.model, self.data)

    def _joint_qpos_address(self, name: str) -> int:
        joint_id = self._mujoco.mj_name2id(
            self.model, self._mujoco.mjtObj.mjOBJ_JOINT, name
        )
        if joint_id < 0:
            raise RuntimeError(f"MuJoCo joint not found: {name}")
        return int(self.model.jnt_qposadr[joint_id])

    def _joint_dof_address(self, name: str) -> int:
        joint_id = self._mujoco.mj_name2id(
            self.model, self._mujoco.mjtObj.mjOBJ_JOINT, name
        )
        if joint_id < 0:
            raise RuntimeError(f"MuJoCo joint not found: {name}")
        return int(self.model.jnt_dofadr[joint_id])

    def _actuator_id(self, name: str) -> int:
        actuator_id = self._mujoco.mj_name2id(
            self.model, self._mujoco.mjtObj.mjOBJ_ACTUATOR, name
        )
        if actuator_id < 0:
            raise RuntimeError(f"MuJoCo actuator not found: {name}")
        return int(actuator_id)

    def client(self, side: str, *, controller_id: str | None = None) -> SimArmClient:
        if side not in ("left", "right"):
            raise ValueError("side must be left or right")
        return SimArmClient(self, side, controller_id=controller_id)

    def command(
        self,
        side: str,
        q_target: np.ndarray,
        gripper_width: float,
        pair_sequence: int,
    ) -> None:
        target = np.asarray(q_target, dtype=float)
        if target.shape != (7,) or not np.isfinite(target).all():
            raise ValueError("q_target must contain seven finite values")
        if np.any(target < PANDA_JOINT_LOWER) or np.any(target > PANDA_JOINT_UPPER):
            raise ValueError("q_target is outside Panda joint limits")
        if not 0.0 <= gripper_width <= 0.08:
            raise ValueError("gripper_width must be in [0, 0.08]")
        with self._lock:
            if self._stopped:
                raise RuntimeError("simulation is stopped")
            self._target[side] = target.copy()
            self._gripper_width[side] = float(gripper_width)
            self._holding[side] = False
            self._applied_pair_sequence[side] = int(pair_sequence)

    def preview(
        self,
        left_q_target: np.ndarray,
        right_q_target: np.ndarray,
        left_gripper_width: float,
        right_gripper_width: float,
    ) -> None:
        """Update both simulated followers without arming the coordinator."""
        targets = {
            "left": np.asarray(left_q_target, dtype=float),
            "right": np.asarray(right_q_target, dtype=float),
        }
        widths = {
            "left": float(left_gripper_width),
            "right": float(right_gripper_width),
        }
        for target in targets.values():
            if target.shape != (7,) or not np.isfinite(target).all():
                raise ValueError("preview targets must contain seven finite values")
            if np.any(target < PANDA_JOINT_LOWER) or np.any(target > PANDA_JOINT_UPPER):
                raise ValueError("preview target is outside Panda joint limits")
        if any(not 0.0 <= width <= 0.08 for width in widths.values()):
            raise ValueError("preview gripper widths must be in [0, 0.08]")
        with self._lock:
            if self._stopped:
                raise RuntimeError("simulation is stopped")
            for side in ("left", "right"):
                self._target[side] = targets[side].copy()
                self._gripper_width[side] = widths[side]
                self._holding[side] = False

    def hold(self, side: str, pair_sequence: int) -> None:
        with self._lock:
            q = self.data.qpos[self._joint_qpos[side]].copy()
            self._target[side] = q
            self._reference[side] = q
            self._holding[side] = True
            self._applied_pair_sequence[side] = int(pair_sequence)

    def stop(self) -> None:
        with self._lock:
            self._stopped = True
            for side in ("left", "right"):
                self._holding[side] = True

    def step(self) -> None:
        with self._lock:
            if self._stopped:
                return
            for side in ("left", "right"):
                if not self._holding[side]:
                    self._reference[side] = self._target[side].copy()
                self.data.ctrl[self._arm_actuators[side]] = self._reference[side]
                self.data.ctrl[self._hand_actuator[side]] = (
                    255.0 * self._gripper_width[side] / 0.08
                )
            self._mujoco.mj_step(self.model, self.data)
            self._state_sequence += 1
            self._last_state_s = time.monotonic()

    def state(self, side: str) -> dict[str, Any]:
        with self._lock:
            q = self.data.qpos[self._joint_qpos[side]].copy()
            dq = self.data.qvel[self._joint_dof[side]].copy()
            fingers = self.data.qpos[self._finger_qpos[side]]
            width = float(np.clip(np.sum(fingers), 0.0, 0.08))
            now = time.monotonic()
            return {
                "ok": True,
                "protocol": 1,
                "mock": True,
                "simulation": "mujoco",
                "session": self._session[side],
                "claimed": self._controller_owner[side] is not None,
                "ready": not self._stopped,
                "armed": not self._holding[side],
                "holding": self._holding[side],
                "hold_ready": self._holding[side],
                "stopping": self._stopped,
                "stopped": self._stopped,
                "fault_code": 0,
                "fault": "none",
                "q": q.tolist(),
                "dq": dq.tolist(),
                "q_reference": self._reference[side].tolist(),
                "tau_command": [0.0] * 7,
                "O_T_EE": np.eye(4).reshape(-1).tolist(),
                "state_sequence": self._state_sequence,
                "state_age_s": now - self._last_state_s,
                "gripper_width": width,
                "gripper_max_width": 0.08,
                "home_profile_version": 1,
                "home_open_supported": True,
                "gripper_open_width": 0.08,
                "gripper_command_deadband": 0.001,
                "gripper_is_grasped": False,
                "gripper_age_s": now - self._last_state_s,
                "applied_sequence": self._command_sequence[side],
                "applied_pair_sequence": self._applied_pair_sequence[side],
                "last_sequence": self._command_sequence[side],
            }


class SimArmClient:
    """Coordinator-compatible client for one arm in ``DualPandaMujoco``."""

    def __init__(
        self,
        simulation: DualPandaMujoco,
        side: str,
        *,
        controller_id: str | None = None,
    ) -> None:
        self.simulation = simulation
        self.side = side
        self.controller_id = controller_id or uuid.uuid4().hex

    def state(self) -> dict[str, Any]:
        return self.simulation.state(self.side)

    def claim(self) -> dict[str, Any]:
        with self.simulation._lock:
            owner = self.simulation._controller_owner[self.side]
            if owner not in (None, self.controller_id):
                raise RuntimeError(f"{self.side} simulation arm is already claimed")
            self.simulation._controller_owner[self.side] = self.controller_id
        return self.state()

    def command(
        self,
        q_target: list[float],
        gripper_width: float,
        *,
        state_sequence: int,
        pair_sequence: int,
        motion_profile: str = "teleop",
    ) -> dict[str, Any]:
        del state_sequence
        with self.simulation._lock:
            self.simulation._command_sequence[self.side] += 1
            sequence = self.simulation._command_sequence[self.side]
        if motion_profile not in ("teleop", "home", "home_open"):
            raise ValueError("unknown motion profile")
        if motion_profile == "home":
            gripper_width = self.simulation._gripper_width[self.side]
        self.simulation.command(
            self.side, np.asarray(q_target), gripper_width, pair_sequence
        )
        return {"ok": True, "sequence": sequence, "pair_sequence": pair_sequence}

    def hold(self, *, state_sequence: int, pair_sequence: int) -> dict[str, Any]:
        del state_sequence
        with self.simulation._lock:
            self.simulation._command_sequence[self.side] += 1
            sequence = self.simulation._command_sequence[self.side]
        self.simulation.hold(self.side, pair_sequence)
        return {"ok": True, "sequence": sequence, "pair_sequence": pair_sequence}

    def stop(self) -> None:
        self.simulation.stop()
