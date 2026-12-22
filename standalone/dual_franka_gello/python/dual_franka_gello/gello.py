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

"""RoboLab-compatible GELLO sampling without importing the collection stack."""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from typing import Any

import numpy as np

PANDA_JOINT_LOWER = np.array(
    [-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973]
)
PANDA_JOINT_UPPER = np.array([2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973])


def _vector(value: Any, length: int, name: str) -> np.ndarray:
    result = np.asarray(value, dtype=float)
    if result.shape != (length,) or not np.isfinite(result).all():
        raise ValueError(f"{name} must contain {length} finite values")
    return result


def dynamixel_position_to_radians(raw_count: int) -> float:
    """Convert one signed Dynamixel extended-position count to radians."""
    signed_count = int(raw_count)
    if signed_count > 0x7FFFFFFF:
        signed_count -= 0x100000000
    return signed_count / 2048.0 * np.pi


@dataclass(frozen=True)
class GelloConfig:
    """Fixed encoder mapping and reference pose for one Panda GELLO."""

    port: str
    joint_ids: tuple[int, ...]
    joint_offsets: tuple[float, ...]
    joint_signs: tuple[int, ...]
    gripper_config: tuple[int, float, float]
    gello_reference_joints_rad: tuple[float, ...]
    robot_reference_joints_rad: tuple[float, ...]
    baudrate: int = 57600
    max_sample_age_s: float = 0.05
    startup_timeout_s: float = 2.0
    read_period_s: float = 0.001

    @classmethod
    def from_mapping(cls, value: dict[str, Any]) -> "GelloConfig":
        config = cls(
            port=str(value["port"]),
            joint_ids=tuple(int(entry) for entry in value["joint_ids"]),
            joint_offsets=tuple(float(entry) for entry in value["joint_offsets"]),
            joint_signs=tuple(int(entry) for entry in value["joint_signs"]),
            gripper_config=(
                int(value["gripper_config"][0]),
                float(value["gripper_config"][1]),
                float(value["gripper_config"][2]),
            ),
            gello_reference_joints_rad=tuple(
                float(entry) for entry in value["gello_reference_joints_rad"]
            ),
            robot_reference_joints_rad=tuple(
                float(entry) for entry in value["robot_reference_joints_rad"]
            ),
            baudrate=int(value.get("baudrate", 57600)),
            max_sample_age_s=float(value.get("max_sample_age_s", 0.05)),
            startup_timeout_s=float(value.get("startup_timeout_s", 2.0)),
            read_period_s=float(value.get("read_period_s", 0.001)),
        )
        config.validate()
        return config

    def validate(self) -> None:
        if not self.port:
            raise ValueError("GELLO port must not be empty")
        if (
            len(self.joint_ids) != 7
            or len(self.joint_offsets) != 7
            or len(self.joint_signs) != 7
        ):
            raise ValueError("each GELLO needs seven joint ids, offsets, and signs")
        if len(set(self.joint_ids + (self.gripper_config[0],))) != 8:
            raise ValueError("GELLO arm and gripper servo ids must be unique")
        if any(sign not in (-1, 1) for sign in self.joint_signs):
            raise ValueError("GELLO joint signs must be -1 or 1")
        _vector(self.joint_offsets, 7, "GELLO joint_offsets")
        gripper_angles = _vector(
            self.gripper_config[1:], 2, "GELLO gripper open/closed angles"
        )
        if abs(float(gripper_angles[1] - gripper_angles[0])) < 1e-6:
            raise ValueError("GELLO gripper open and closed angles must differ")
        leader = _vector(self.gello_reference_joints_rad, 7, "GELLO reference joints")
        robot = _vector(self.robot_reference_joints_rad, 7, "robot reference joints")
        if not np.array_equal(leader[:6], robot[:6]):
            raise ValueError("RoboLab J7 remapping requires identical J1-J6 references")
        for name, joints in (("GELLO", leader), ("robot", robot)):
            if np.any(joints < PANDA_JOINT_LOWER) or np.any(joints > PANDA_JOINT_UPPER):
                raise ValueError(f"{name} reference is outside Panda joint limits")
        if self.baudrate <= 0:
            raise ValueError("GELLO baudrate must be positive")
        if not 0.0 < self.max_sample_age_s <= 1.0:
            raise ValueError("max_sample_age_s must be in (0, 1]")
        if not 0.1 <= self.startup_timeout_s <= 30.0:
            raise ValueError("startup_timeout_s must be in [0.1, 30]")
        if not 0.0005 <= self.read_period_s <= self.max_sample_age_s:
            raise ValueError(
                "read_period_s must be at least 0.5 ms and no older than samples"
            )

    @property
    def j7_offset_rad(self) -> float:
        return float(
            self.robot_reference_joints_rad[6] - self.gello_reference_joints_rad[6]
        )


class PandaJointPositionNormalizer:
    """Continuously unwrap GELLO arm angles and clip them to Panda limits."""

    def __init__(self) -> None:
        self._previous_phase: np.ndarray | None = None
        self._continuous: np.ndarray | None = None

    def normalize(self, joints: np.ndarray) -> tuple[np.ndarray, tuple[int, ...]]:
        arm = _vector(joints, 7, "GELLO arm reading")
        turn = 2.0 * np.pi
        phase = np.remainder(arm, turn)
        if self._previous_phase is None:
            center = (PANDA_JOINT_LOWER + PANDA_JOINT_UPPER) / 2.0
            continuous = center + np.remainder(phase - center + np.pi, turn) - np.pi
            legal = (arm >= PANDA_JOINT_LOWER) & (arm <= PANDA_JOINT_UPPER)
            continuous = np.where(legal, arm, continuous)
        else:
            delta = np.remainder(phase - self._previous_phase + np.pi, turn) - np.pi
            continuous = self._continuous + delta
        result = np.clip(continuous, PANDA_JOINT_LOWER, PANDA_JOINT_UPPER)
        clipped = tuple(
            int(index) + 1 for index in np.flatnonzero(result != continuous)
        )
        self._previous_phase = phase
        self._continuous = continuous
        return result, clipped

    @property
    def continuous(self) -> np.ndarray | None:
        return None if self._continuous is None else self._continuous.copy()


class GelloMapper:
    """Apply the same encoder, filter, reference, and limit order as RoboLab."""

    def __init__(self, config: GelloConfig) -> None:
        config.validate()
        self._offsets = np.r_[np.asarray(config.joint_offsets, dtype=float), 0.0]
        self._signs = np.r_[np.asarray(config.joint_signs, dtype=float), 1.0]
        self._gripper_open_close = np.deg2rad(
            np.asarray(config.gripper_config[1:], dtype=float)
        )
        self._j7_offset_rad = config.j7_offset_rad
        self._last: np.ndarray | None = None
        self._normalizer = PandaJointPositionNormalizer()
        self.last_unclipped_target: np.ndarray | None = None
        self.last_clipped_joints: tuple[int, ...] = ()

    def map(self, raw_positions_rad: np.ndarray) -> np.ndarray:
        state = (
            _vector(raw_positions_rad, 8, "raw GELLO reading") - self._offsets
        ) * self._signs
        state[-1] = np.clip(
            (state[-1] - self._gripper_open_close[0])
            / (self._gripper_open_close[1] - self._gripper_open_close[0]),
            0.0,
            1.0,
        )
        if self._last is not None:
            state = 0.01 * self._last + 0.99 * state
        self._last = state.copy()
        state[6] += self._j7_offset_rad
        command, clipped = self._normalizer.normalize(state[:7])
        self.last_unclipped_target = self._normalizer.continuous
        self.last_clipped_joints = clipped
        return np.r_[command, state[7]]


class GelloReader:
    """Read a background Dynamixel cache and reject stale leader samples."""

    def __init__(self, config: GelloConfig) -> None:
        from dynamixel_sdk import GroupSyncRead, PacketHandler, PortHandler
        from dynamixel_sdk.robotis_def import COMM_SUCCESS

        config.validate()
        self.config = config
        self._comm_success = COMM_SUCCESS
        self._ids = config.joint_ids + (config.gripper_config[0],)
        self._port = PortHandler(config.port)
        self._packet = PacketHandler(2.0)
        self._sync_read = None
        self._condition = threading.Condition()
        self._stop = threading.Event()
        self._latest_raw: np.ndarray | None = None
        self._last_successful_read_s = 0.0
        self._last_comm_error: int | None = None
        self._reader_failure: Exception | None = None
        self._thread: threading.Thread | None = None
        self._closed = False
        self._mapper = GelloMapper(config)
        try:
            if not self._port.openPort() or not self._port.setBaudRate(config.baudrate):
                raise RuntimeError(f"could not open GELLO serial port {config.port}")
            for servo_id in self._ids:
                result, error = self._packet.write1ByteTxRx(self._port, servo_id, 64, 0)
                if result != self._comm_success or error != 0:
                    raise RuntimeError(
                        f"could not disable torque for GELLO servo {servo_id}: "
                        f"comm={result} error={error}"
                    )
            self._sync_read = GroupSyncRead(self._port, self._packet, 128, 8)
            for servo_id in self._ids:
                if not self._sync_read.addParam(servo_id):
                    raise RuntimeError(f"could not register GELLO servo {servo_id}")
            self._thread = threading.Thread(
                target=self._read_loop,
                name=f"gello-reader-{config.gripper_config[0]}-{id(self):x}",
                daemon=True,
            )
            self._thread.start()
            self._wait_for_first_sample()
        except Exception:
            self.close()
            raise

    def _wait_for_first_sample(self) -> None:
        deadline = time.monotonic() + self.config.startup_timeout_s
        with self._condition:
            while self._latest_raw is None and self._reader_failure is None:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    detail = (
                        ""
                        if self._last_comm_error is None
                        else f"; last communication code {self._last_comm_error}"
                    )
                    raise TimeoutError(f"GELLO produced no sample{detail}")
                self._condition.wait(remaining)
            if self._reader_failure is not None:
                raise RuntimeError(
                    "GELLO reader thread failed"
                ) from self._reader_failure

    def _read_loop(self) -> None:
        try:
            while not self._stop.is_set():
                started = time.monotonic()
                raw, comm_error = self._read_raw_once()
                with self._condition:
                    self._last_comm_error = comm_error
                    if raw is not None:
                        self._latest_raw = raw
                        self._last_successful_read_s = time.monotonic()
                    self._condition.notify_all()
                remaining = self.config.read_period_s - (time.monotonic() - started)
                self._stop.wait(max(0.0, remaining))
        except Exception as exc:
            with self._condition:
                self._reader_failure = exc
                self._condition.notify_all()

    def _read_raw_once(self) -> tuple[np.ndarray | None, int | None]:
        result = self._sync_read.txRxPacket()
        if result != self._comm_success:
            return None, int(result)
        positions = np.empty(len(self._ids), dtype=float)
        for index, servo_id in enumerate(self._ids):
            if not self._sync_read.isAvailable(servo_id, 132, 4):
                raise RuntimeError(f"GELLO position unavailable for servo {servo_id}")
            raw = int(self._sync_read.getData(servo_id, 132, 4))
            positions[index] = dynamixel_position_to_radians(raw)
        return positions, None

    def read(self) -> np.ndarray:
        with self._condition:
            failure = self._reader_failure
            raw = None if self._latest_raw is None else self._latest_raw.copy()
            stamp = self._last_successful_read_s
            comm_error = self._last_comm_error
        if failure is not None:
            raise RuntimeError("GELLO reader thread failed") from failure
        age = time.monotonic() - stamp
        if (
            raw is None
            or stamp <= 0.0
            or not 0.0 <= age <= self.config.max_sample_age_s
        ):
            detail = "" if comm_error is None else f", communication code {comm_error}"
            raise RuntimeError(f"stale GELLO sample: {age:.3f}s{detail}")
        return self._mapper.map(raw)

    def raw_positions_rad(self) -> np.ndarray:
        """Return the latest fresh J1-J8 encoder positions before mapping."""
        with self._condition:
            failure = self._reader_failure
            raw = None if self._latest_raw is None else self._latest_raw.copy()
            stamp = self._last_successful_read_s
            comm_error = self._last_comm_error
        if failure is not None:
            raise RuntimeError("GELLO reader thread failed") from failure
        age = time.monotonic() - stamp
        if (
            raw is None
            or stamp <= 0.0
            or not 0.0 <= age <= self.config.max_sample_age_s
        ):
            detail = "" if comm_error is None else f", communication code {comm_error}"
            raise RuntimeError(f"stale GELLO sample: {age:.3f}s{detail}")
        return raw

    @property
    def sample_age_s(self) -> float:
        with self._condition:
            stamp = self._last_successful_read_s
        return float("inf") if stamp <= 0.0 else time.monotonic() - stamp

    @property
    def last_unclipped_target(self) -> np.ndarray | None:
        value = self._mapper.last_unclipped_target
        return None if value is None else value.copy()

    @property
    def last_clipped_joints(self) -> tuple[int, ...]:
        return self._mapper.last_clipped_joints

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        self._stop.set()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=1.0)
            if thread.is_alive():
                self._port.closePort()
                thread.join(timeout=1.0)
        sync_read = self._sync_read
        if sync_read is not None and (thread is None or not thread.is_alive()):
            sync_read.clearParam()
        self._port.closePort()
