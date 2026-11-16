# Copyright 2026 The RPent Authors. Apache-2.0.
"""Open-Teach Quest wire protocol and bounded hand-to-Franka retargeting."""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

OCULUS_KEYPOINT_COUNT = 24
INDEX_KNUCKLE = 6
PINKY_KNUCKLE = 16
THUMB_TIP = 19
INDEX_TIP = 20


def normalize_open_teach_switch(value: str) -> str:
    """Match Open-Teach's detector: only ``Low`` selects the low/stop state."""
    return "Low" if value == "Low" else "High"


@dataclass(frozen=True)
class QuestPorts:
    """Ports embedded in Open-Teach's ``SingleArmBot.apk``."""

    keypoints: int = 8087
    resolution: int = 8095
    pause: int = 8100
    camera: int = 10505


@dataclass(frozen=True)
class QuestSnapshot:
    """Latest conflated Quest state received by the workstation."""

    sequence: int
    kind: str | None
    keypoints: np.ndarray | None
    resolution: str
    pause: str
    updated_monotonic_s: float
    error: str | None = None

    def active(self, now: float, *, stale_after_s: float) -> bool:
        """Return whether this snapshot may generate robot motion."""
        return bool(
            self.kind == "absolute"
            and self.keypoints is not None
            and self.pause == "High"
            and 0 <= now - self.updated_monotonic_s <= stale_after_s
        )


def parse_hand_message(payload: bytes | str) -> tuple[str, np.ndarray]:
    """Decode one Open-Teach hand message into 24 finite XYZ keypoints."""
    if isinstance(payload, bytes):
        try:
            text = payload.decode("utf-8")
        except UnicodeDecodeError as exc:
            raise ValueError("Quest keypoint message is not UTF-8") from exc
    elif isinstance(payload, str):
        text = payload
    else:
        raise ValueError("Quest keypoint message must be bytes or text")
    marker, separator, vectors = text.strip().partition(":")
    if separator != ":" or marker not in {"absolute", "relative"}:
        raise ValueError("Quest keypoint message has an unknown mode marker")
    values: list[list[float]] = []
    for raw_vector in vectors.rstrip(":").split("|"):
        fields = raw_vector.split(",")
        if len(fields) < 3:
            raise ValueError("Quest keypoint vector has fewer than three fields")
        try:
            values.append([float(fields[0]), float(fields[1]), float(fields[2])])
        except ValueError as exc:
            raise ValueError("Quest keypoint vector is not numeric") from exc
    points = np.asarray(values, dtype=float)
    if points.shape != (OCULUS_KEYPOINT_COUNT, 3) or not np.isfinite(points).all():
        raise ValueError(f"Quest keypoints must be finite [{OCULUS_KEYPOINT_COUNT}, 3]")
    return marker, points


def _normalize(vector: np.ndarray, name: str) -> np.ndarray:
    norm = float(np.linalg.norm(vector))
    if not np.isfinite(norm) or norm < 1e-6:
        raise ValueError(f"Quest hand frame is degenerate at {name}")
    return vector / norm


def hand_frame(keypoints: np.ndarray) -> np.ndarray:
    """Build the Open-Teach wrist frame and project its rotation onto SO(3)."""
    points = np.asarray(keypoints, dtype=float)
    if points.shape != (OCULUS_KEYPOINT_COUNT, 3) or not np.isfinite(points).all():
        raise ValueError("Quest hand frame needs 24 finite XYZ keypoints")
    origin = points[0]
    index = points[INDEX_KNUCKLE] - origin
    pinky = points[PINKY_KNUCKLE] - origin
    x_axis = _normalize(index - pinky, "knuckle span")
    y_axis = _normalize(np.cross(index, pinky), "palm normal")
    z_axis = _normalize(index + pinky, "palm direction")
    raw_rotation = np.column_stack((x_axis, y_axis, z_axis))
    left, _, right = np.linalg.svd(raw_rotation)
    rotation = left @ right
    if np.linalg.det(rotation) < 0:
        left[:, -1] *= -1
        rotation = left @ right
    frame = np.eye(4)
    frame[:3, :3] = rotation
    frame[:3, 3] = origin
    return frame


class QuestPoseMapper:
    """Retarget relative Quest wrist motion to a bounded Franka pose target."""

    def __init__(self, config: dict[str, Any], *, gripper_max_width: float) -> None:
        rotation = np.asarray(
            config.get(
                "quest_to_robot_rotation",
                [
                    [2**-0.5, 2**-0.5, 0.0],
                    [-(2**-0.5), 2**-0.5, 0.0],
                    [0.0, 0.0, 1.0],
                ],
            ),
            dtype=float,
        )
        if (
            rotation.shape != (3, 3)
            or not np.isfinite(rotation).all()
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(rotation), 1, atol=1e-6)
        ):
            raise ValueError("vr_teleop.quest_to_robot_rotation must be a rotation")
        self._quest_to_robot = np.eye(4)
        self._quest_to_robot[:3, :3] = rotation
        self._quest_to_robot_inverse = np.linalg.inv(self._quest_to_robot)
        self._translation_scales = {
            "High": float(config.get("translation_scale_high", 1.0)),
            "Low": float(config.get("translation_scale_low", 0.6)),
        }
        if any(not 0 < value <= 2 for value in self._translation_scales.values()):
            raise ValueError("Quest translation scales must be in (0, 2]")
        self._max_displacement = np.asarray(
            config.get("max_displacement_m", [0.20, 0.20, 0.20]), dtype=float
        )
        self._max_rotation = float(config.get("max_rotation_from_start_rad", 1.0))
        self._pose_alpha = float(config.get("pose_filter_alpha", 0.35))
        self._pinch_closed = float(config.get("pinch_closed_m", 0.025))
        self._pinch_open = float(config.get("pinch_open_m", 0.075))
        self._gripper_alpha = float(config.get("gripper_filter_alpha", 0.35))
        self._gripper_max_width = float(gripper_max_width)
        if (
            self._max_displacement.shape != (3,)
            or not np.isfinite(self._max_displacement).all()
            or np.any(self._max_displacement <= 0)
            or not np.isfinite(self._max_rotation)
            or self._max_rotation <= 0
            or not 0 < self._pose_alpha <= 1
            or not 0 < self._gripper_alpha <= 1
            or not 0 <= self._pinch_closed < self._pinch_open
            or not np.isfinite(self._gripper_max_width)
            or self._gripper_max_width <= 0
        ):
            raise ValueError("Invalid vr_teleop retargeting limits")
        self.invalidate()

    @staticmethod
    def _rigid_pose(value: Any, name: str) -> np.ndarray:
        pose = np.asarray(value, dtype=float)
        if pose.shape != (4, 4) or not np.isfinite(pose).all():
            raise ValueError(f"{name} must be a finite 4x4 pose")
        rotation = pose[:3, :3]
        if (
            not np.allclose(pose[3], [0, 0, 0, 1], atol=1e-6, rtol=0)
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5, rtol=0)
            or not np.isclose(np.linalg.det(rotation), 1, atol=1e-5, rtol=0)
        ):
            raise ValueError(f"{name} is not a rigid transform")
        return pose

    def invalidate(self) -> None:
        """Require a fresh hand/robot baseline before the next motion target."""
        self._hand_initial: np.ndarray | None = None
        self._robot_initial: np.ndarray | None = None
        self._filtered_pose: np.ndarray | None = None
        self._filtered_width: float | None = None

    @property
    def calibrated(self) -> bool:
        return self._hand_initial is not None and self._robot_initial is not None

    def reset(
        self, robot_pose: Any, keypoints: np.ndarray, current_gripper_width: float
    ) -> None:
        """Latch matching robot and Quest frames without generating motion."""
        self._robot_initial = self._rigid_pose(robot_pose, "robot pose").copy()
        self._hand_initial = hand_frame(keypoints)
        self._filtered_pose = self._robot_initial.copy()
        self._filtered_width = float(
            np.clip(current_gripper_width, 0, self._gripper_max_width)
        )

    def _gripper_width(self, keypoints: np.ndarray) -> tuple[float, float]:
        pinch = float(np.linalg.norm(keypoints[THUMB_TIP] - keypoints[INDEX_TIP]))
        normalized = np.clip(
            (pinch - self._pinch_closed) / (self._pinch_open - self._pinch_closed),
            0,
            1,
        )
        requested = float(normalized * self._gripper_max_width)
        previous = (
            self._filtered_width if self._filtered_width is not None else requested
        )
        filtered = previous + self._gripper_alpha * (requested - previous)
        self._filtered_width = float(np.clip(filtered, 0, self._gripper_max_width))
        return self._filtered_width, pinch

    def target(
        self, keypoints: np.ndarray, *, resolution: str
    ) -> tuple[np.ndarray, float, dict[str, float]]:
        """Return a filtered pose and gripper width for one active Quest frame."""
        if not self.calibrated:
            raise RuntimeError("Quest pose mapper must be reset before use")
        assert self._hand_initial is not None
        assert self._robot_initial is not None
        current_hand = hand_frame(keypoints)
        hand_delta = np.linalg.inv(self._hand_initial) @ current_hand
        robot_delta = self._quest_to_robot @ hand_delta @ self._quest_to_robot_inverse
        scale = self._translation_scales.get(resolution, 1.0)
        robot_delta[:3, 3] *= scale
        requested = self._robot_initial @ robot_delta
        displacement = requested[:3, 3] - self._robot_initial[:3, 3]
        if np.any(np.abs(displacement) > self._max_displacement + 1e-12):
            raise ValueError(
                "Quest target exceeds the configured start-relative workspace"
            )
        rotation_from_start = (
            Rotation.from_matrix(requested[:3, :3])
            * Rotation.from_matrix(self._robot_initial[:3, :3]).inv()
        ).magnitude()
        if rotation_from_start > self._max_rotation + 1e-12:
            raise ValueError("Quest target exceeds the configured rotation envelope")
        previous = self._filtered_pose
        assert previous is not None
        filtered = np.eye(4)
        filtered[:3, 3] = previous[:3, 3] + self._pose_alpha * (
            requested[:3, 3] - previous[:3, 3]
        )
        previous_rotation = Rotation.from_matrix(previous[:3, :3])
        requested_rotation = Rotation.from_matrix(requested[:3, :3])
        rotation_step = (requested_rotation * previous_rotation.inv()).as_rotvec()
        filtered[:3, :3] = (
            Rotation.from_rotvec(self._pose_alpha * rotation_step) * previous_rotation
        ).as_matrix()
        self._filtered_pose = filtered
        gripper_width, pinch = self._gripper_width(keypoints)
        return (
            filtered.copy(),
            gripper_width,
            {
                "pinch_distance_m": pinch,
                "translation_from_start_m": float(np.linalg.norm(displacement)),
                "rotation_from_start_rad": float(rotation_from_start),
            },
        )


class QuestReceiver:
    """Receive the three sockets emitted by Open-Teach's single-arm APK."""

    def __init__(self, host: str, ports: QuestPorts) -> None:
        import zmq

        self._zmq = zmq
        self._context = zmq.Context()
        self._sockets: dict[str, Any] = {}
        self._poller = zmq.Poller()
        for name, port in (
            ("keypoints", ports.keypoints),
            ("resolution", ports.resolution),
            ("pause", ports.pause),
        ):
            socket = self._context.socket(zmq.PULL)
            socket.setsockopt(zmq.CONFLATE, 1)
            socket.setsockopt(zmq.LINGER, 0)
            socket.bind(f"tcp://{host}:{port}")
            self._sockets[name] = socket
            self._poller.register(socket, zmq.POLLIN)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._snapshot = QuestSnapshot(0, None, None, "High", "Low", 0.0)

    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(
            target=self._run, name="rpent-quest-receiver", daemon=True
        )
        self._thread.start()

    @staticmethod
    def _text(payload: bytes) -> str:
        try:
            return payload.decode("utf-8").strip()
        except UnicodeDecodeError:
            return "Invalid"

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                events = dict(self._poller.poll(100))
            except self._zmq.ZMQError:
                if self._stop.is_set():
                    return
                raise
            now = time.monotonic()
            with self._lock:
                current = self._snapshot
            sequence = current.sequence
            kind = current.kind
            keypoints = current.keypoints
            resolution = current.resolution
            pause = current.pause
            updated = current.updated_monotonic_s
            error = current.error
            keypoint_socket = self._sockets["keypoints"]
            if keypoint_socket in events:
                payload = keypoint_socket.recv()
                try:
                    kind, keypoints = parse_hand_message(payload)
                    sequence += 1
                    updated = now
                    error = None
                except ValueError as exc:
                    kind, keypoints = None, None
                    updated = now
                    error = str(exc)
            resolution_socket = self._sockets["resolution"]
            if resolution_socket in events:
                value = self._text(resolution_socket.recv())
                resolution = normalize_open_teach_switch(value)
            pause_socket = self._sockets["pause"]
            if pause_socket in events:
                value = self._text(pause_socket.recv())
                pause = normalize_open_teach_switch(value)
            if not events:
                continue
            with self._lock:
                self._snapshot = QuestSnapshot(
                    sequence,
                    kind,
                    None if keypoints is None else keypoints.copy(),
                    resolution,
                    pause,
                    updated,
                    error,
                )

    def snapshot(self) -> QuestSnapshot:
        with self._lock:
            value = self._snapshot
            return QuestSnapshot(
                value.sequence,
                value.kind,
                None if value.keypoints is None else value.keypoints.copy(),
                value.resolution,
                value.pause,
                value.updated_monotonic_s,
                value.error,
            )

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2)
            self._thread = None
        for socket in self._sockets.values():
            socket.close(linger=0)
        self._context.term()
