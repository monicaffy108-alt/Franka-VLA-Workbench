# Copyright 2026 The RPent Authors. Apache-2.0.
"""Collect dual-view Franka demonstrations from an Open-Teach Quest 3 APK."""

from __future__ import annotations

import argparse
import json
import os
import select
import sys
import termios
import time
import tty
import uuid
from datetime import datetime
from pathlib import Path
from typing import Any, Callable

import numpy as np

from robots.franka.native_backend import NativeBackend
from robots.franka.runtime_config import load_robot_config
from robots.franka.vr_cameras import (
    CameraServiceManager,
    DualCameraSampler,
    QuestCameraPublisher,
)
from robots.franka.vr_protocol import QuestPorts, QuestPoseMapper, QuestReceiver
from robots.franka.vr_recording import (
    make_episode_writer,
    source_provenance,
    validate_vr_episode,
)
from rpent.utils.logging import get_logger, init_output_dir

ROOT = Path(__file__).resolve().parents[2]
LOGGER = get_logger("franka_vr")


class TerminalKeys:
    """Read single-character operator commands without blocking control."""

    def __init__(self, stream=None) -> None:
        self.stream = stream or sys.stdin
        self.fd = self.stream.fileno()
        self._settings: list[Any] | None = None

    def __enter__(self) -> TerminalKeys:
        if not os.isatty(self.fd):
            raise ValueError("VR collection requires an interactive terminal")
        self._settings = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        return self

    def read(self) -> list[str]:
        if not select.select([self.fd], [], [], 0)[0]:
            return []
        data = os.read(self.fd, 64)
        if not data:
            raise EOFError("VR collection terminal disconnected")
        return [
            character
            for character in data.decode(errors="ignore").lower()
            if character in "resdq"
        ]

    def __exit__(self, *_args: Any) -> None:
        if self._settings is not None:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self._settings)


class VRCollectionSession:
    """Coordinate Quest retargeting, bridge ACKs, camera pairs, and episodes."""

    def __init__(
        self,
        backend: NativeBackend,
        cameras: DualCameraSampler,
        quest: QuestReceiver,
        mapper: QuestPoseMapper,
        *,
        task: str,
        session: str,
        collector: str,
        task_id: str,
        output: Path,
        provenance: dict[str, str],
        control: dict[str, Any],
        writer_factory: Callable[..., Any] = make_episode_writer,
    ) -> None:
        self.backend = backend
        self.cameras = cameras
        self.quest = quest
        self.mapper = mapper
        self.task = task
        self.session = session
        self.collector = collector
        self.task_id = task_id
        self.output = Path(output)
        self.provenance = provenance
        self.writer_factory = writer_factory
        self.owner = f"quest3-{uuid.uuid4().hex}"
        self.control_hz = float(control.get("control_hz", 15.0))
        self.quest_stale_s = float(control.get("quest_stale_s", 0.25))
        self.max_translation_step_m = float(control.get("max_translation_step_m", 0.01))
        self.max_rotation_step_rad = float(control.get("max_rotation_step_rad", 0.05))
        self.ack_timeout_s = float(control.get("ack_timeout_s", 0.3))
        if (
            not np.isfinite(self.control_hz)
            or self.control_hz <= 0
            or not np.isfinite(self.quest_stale_s)
            or self.quest_stale_s <= 0
        ):
            raise ValueError("VR control frequency and Quest timeout must be positive")
        self.phase = "standby"
        self.writer = None
        self._saving_outcome: str | None = None
        self.last_sequence = -1
        self._holding = False
        self._closed = False

    def start(self) -> None:
        """Reserve the native stream after motion was explicitly enabled."""
        self.backend.begin_stream_control(self.owner)
        LOGGER.info("Quest stream owns Franka control; robot is held pending arm mode")

    def _hold(self, *, invalidate: bool = True) -> dict[str, Any]:
        result = self.backend.hold_stream_control(
            self.owner, ack_timeout_s=self.ack_timeout_s
        )
        if invalidate:
            self.mapper.invalidate()
            self.last_sequence = -1
        self._holding = True
        return result

    def _start_recording(self) -> None:
        snapshot = self.quest.snapshot()
        if not snapshot.active(time.monotonic(), stale_after_s=self.quest_stale_s):
            raise ValueError("Enter blue arm mode on Quest before starting a recording")
        if not self.mapper.calibrated:
            raise ValueError("Wait for Quest arm-mode calibration before recording")
        payload = self.cameras.recording_payload()
        self.output.mkdir(parents=True, exist_ok=True)
        self.writer = self.writer_factory(
            self.output,
            task=self.task,
            session=self.session,
            collector=self.collector,
            task_id=self.task_id,
            robot_ip=self.backend.ip,
            provenance=self.provenance,
            camera_contracts=payload["camera_contracts"],
        )
        self.phase = "recording"
        LOGGER.info("Recording started; press e to end and hold")

    def _saved(self, path: str | Path | None, outcome: str) -> Path | None:
        writer = self.writer
        if writer is None:
            return None
        frame_count = int(getattr(writer, "count", 0))
        self.writer = None
        self._saving_outcome = None
        self.phase = "standby"
        if path is None:
            LOGGER.info("Recording discarded")
            return None
        path = Path(path)
        report = validate_vr_episode(path, self.provenance)
        LOGGER.info("Saved %s frames to %s", report["frames"], path)
        if report["frames"] != frame_count:
            raise RuntimeError(
                "Saved VR episode frame count changed during finalization"
            )
        return path

    def _finish(self, outcome: str, reason: str) -> Path | None:
        writer = self.writer
        if writer is None:
            return None
        if hasattr(writer, "begin_finish") and hasattr(writer, "poll_finished"):
            writer.begin_finish(outcome, reason)
            self._saving_outcome = outcome
            self.phase = "saving"
            LOGGER.info("Arm held; waiting for recording storage")
            return None
        return self._saved(writer.finish(outcome, reason), outcome)

    def handle_keys(self, keys: list[str]) -> bool:
        """Apply one batch of explicit operator recording commands."""
        for key in keys:
            if key == "q":
                return False
            if key == "r" and self.phase == "standby":
                try:
                    self._start_recording()
                except ValueError as exc:
                    LOGGER.warning("Recording not started: %s", exc)
            elif key == "e" and self.phase == "recording":
                self._hold()
                self.phase = "review"
                LOGGER.info("Review hold: press s to save or d to discard")
            elif key == "s" and self.phase == "review":
                self._finish("success", "operator accepted Quest demonstration")
            elif key == "d" and self.phase == "review":
                self._finish("aborted", "operator discarded Quest demonstration")
        return True

    def tick(self) -> dict[str, Any]:
        """Process the latest conflated Quest frame and optionally record it."""
        if self.writer is not None:
            self.writer.check()
        if self.phase == "saving":
            if not self._holding:
                self._hold()
            writer = self.writer
            assert writer is not None
            path = writer.poll_finished()
            if path is not None or writer.finished:
                outcome = self._saving_outcome or "aborted"
                self._saved(path, outcome)
                return {"phase": self.phase, "motion": "saved"}
            return {"phase": self.phase, "motion": "held_while_saving"}
        if self.phase == "review":
            if not self._holding:
                self._hold()
            return {"phase": self.phase, "motion": "held_for_review"}
        snapshot = self.quest.snapshot()
        now = time.monotonic()
        if not snapshot.active(now, stale_after_s=self.quest_stale_s):
            if not self._holding or self.mapper.calibrated:
                self._hold()
            return {
                "phase": self.phase,
                "motion": "held",
                "quest_error": snapshot.error,
            }
        assert snapshot.keypoints is not None
        if not self.mapper.calibrated:
            held = self._hold(invalidate=False)
            state = held["state"]
            self.mapper.reset(
                self.backend.matrix(state),
                snapshot.keypoints,
                float(state["gripper_width"]),
            )
            self.last_sequence = snapshot.sequence
            self._holding = False
            LOGGER.info("Quest arm mode calibrated at the current robot pose")
            return {"phase": self.phase, "motion": "calibrated"}
        if snapshot.sequence == self.last_sequence:
            return {"phase": self.phase, "motion": "waiting_for_quest_frame"}
        target, gripper_width, metrics = self.mapper.target(
            snapshot.keypoints, resolution=snapshot.resolution
        )
        result = self.backend.stream_pose_target(
            self.owner,
            target,
            gripper_width,
            max_translation_step_m=self.max_translation_step_m,
            max_rotation_step_rad=self.max_rotation_step_rad,
            ack_timeout_s=self.ack_timeout_s,
        )
        self.last_sequence = snapshot.sequence
        self._holding = False
        if self.phase == "recording":
            audit = result["bridge_ack"]
            sample_time = float(audit["state_client_receive_s"])
            payload = self.cameras.recording_payload(reference_monotonic_s=sample_time)
            bridge_reply = audit["bridge_reply"]
            self.writer.append(
                q=np.asarray(audit["measured_q"], dtype=float),
                target=np.asarray(audit["q_target"], dtype=float),
                width=float(audit["measured_gripper_width"]),
                command_width=float(audit["gripper_width_target"]),
                frames=payload["frames"],
                timestamp=sample_time,
                state_sequence=int(audit["state_sequence"]),
                command_sequence=int(bridge_reply["sequence"]),
                ack=bridge_reply.get("ok") is True,
                state_age=float(audit["state_age_s"]),
                gripper_age=float(audit["gripper_age_s"]),
                camera_metadata=payload["camera_metadata"],
                depths=payload["depths"],
                quest={
                    "keypoints": snapshot.keypoints,
                    "sequence": snapshot.sequence,
                    "receive_monotonic_s": snapshot.updated_monotonic_s,
                    "resolution": snapshot.resolution,
                    "pinch_distance_m": metrics["pinch_distance_m"],
                },
            )
        return {"phase": self.phase, "motion": "commanded", **metrics}

    def close(self) -> None:
        """Abort unfinished data, hold the arm, and release stream ownership."""
        if self._closed:
            return
        self._closed = True
        try:
            if self.writer is not None:
                try:
                    try:
                        self._hold()
                    except (RuntimeError, ValueError, TimeoutError):
                        pass
                    self.writer.finish(
                        self._saving_outcome or "aborted",
                        "VR collection process stopped",
                    )
                finally:
                    self.writer.close_incomplete()
                    self.writer = None
        finally:
            self.backend.end_stream_control(self.owner)


def _session_name(value: str | None) -> str:
    if value:
        return value
    return "quest3_" + datetime.now().strftime("%Y%m%d_%H%M%S")


def _ports(args: argparse.Namespace, config: dict[str, Any]) -> QuestPorts:
    ports = dict(config.get("ports", {}))
    return QuestPorts(
        keypoints=args.keypoint_port or int(ports.get("keypoints", 8087)),
        resolution=args.resolution_port or int(ports.get("resolution", 8095)),
        pause=args.pause_port or int(ports.get("pause", 8100)),
        camera=args.camera_port or int(ports.get("camera", 10505)),
    )


def probe_quest_stream(
    quest: QuestReceiver,
    *,
    first_frame_timeout_s: float = 60.0,
    observation_s: float = 5.0,
    stale_after_s: float = 0.25,
    minimum_new_frames: int = 3,
    monotonic: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
) -> dict[str, Any]:
    """Verify that the Quest sends more than one fresh, valid hand frame."""
    if (
        not np.isfinite(first_frame_timeout_s)
        or first_frame_timeout_s <= 0
        or not np.isfinite(observation_s)
        or observation_s <= 0
        or not np.isfinite(stale_after_s)
        or stale_after_s <= 0
    ):
        raise ValueError("Quest probe timeouts must be positive and finite")
    if type(minimum_new_frames) is not int or minimum_new_frames < 1:
        raise ValueError("Quest probe minimum frame count must be a positive integer")

    def snapshot():
        value = quest.snapshot()
        if value.error:
            raise ValueError(f"Quest keypoint stream is invalid: {value.error}")
        return value

    deadline = monotonic() + first_frame_timeout_s
    first = snapshot()
    while first.sequence < 1 or first.keypoints is None:
        remaining = deadline - monotonic()
        if remaining <= 0:
            raise TimeoutError(
                "No valid Quest keypoint frame arrived before the smoke-test timeout"
            )
        sleep(min(0.02, remaining))
        first = snapshot()

    observation_deadline = monotonic() + observation_s
    last = first
    while True:
        remaining = observation_deadline - monotonic()
        if remaining <= 0:
            break
        sleep(min(0.02, remaining))
        candidate = snapshot()
        if candidate.sequence >= last.sequence:
            last = candidate

    new_frames = last.sequence - first.sequence
    if new_frames < minimum_new_frames:
        raise RuntimeError(
            "Quest keypoint stream did not remain live: received "
            f"{new_frames} new frames during {observation_s:.1f} seconds"
        )
    age = monotonic() - last.updated_monotonic_s
    if not np.isfinite(age) or not 0 <= age <= stale_after_s:
        raise RuntimeError(f"Quest keypoint stream ended stale after {age:.3f} seconds")
    return {
        "first_sequence": first.sequence,
        "last_sequence": last.sequence,
        "new_frames": new_frames,
        "observation_s": observation_s,
        "last_frame_age_s": age,
        "mode": last.kind,
        "resolution": last.resolution,
        "pause": last.pause,
        "keypoint_count": int(last.keypoints.shape[0]),
    }


def main() -> None:
    """Run a physical Quest 3 collection session with explicit motion opt-in."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--robot-config",
        type=Path,
        default=ROOT / "robots/franka/config/robot3.yaml",
    )
    parser.add_argument("--robot-ip", default="172.16.0.60")
    parser.add_argument("--task", required=True, help="Natural-language task label")
    parser.add_argument("--task-id", default="vr", help="Short filename prefix")
    parser.add_argument("--collector", required=True)
    parser.add_argument("--session")
    parser.add_argument("--output", type=Path, default=ROOT / "data/franka_vr")
    parser.add_argument("--host", default="0.0.0.0", help="Quest-facing bind address")
    parser.add_argument("--keypoint-port", type=int)
    parser.add_argument("--resolution-port", type=int)
    parser.add_argument("--pause-port", type=int)
    parser.add_argument("--camera-port", type=int)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--enable-motion", action="store_true")
    mode.add_argument("--inspect", action="store_true")
    mode.add_argument("--quest-smoke-test", action="store_true")
    parser.add_argument("--quest-smoke-timeout-s", type=float, default=60.0)
    parser.add_argument("--quest-smoke-observation-s", type=float, default=5.0)
    parser.add_argument("--no-auto-start-cameras", action="store_true")
    args = parser.parse_args()

    session_name = _session_name(args.session)
    log_dir = args.output / session_name / "logs"
    init_output_dir(log_dir)
    provenance = source_provenance()
    config = load_robot_config(args.robot_config, robot_ip=args.robot_ip)
    backend = NativeBackend(config)
    vr_config = dict(config.get("vr_teleop", {}))
    ports = _ports(args, vr_config)
    camera_manager = CameraServiceManager(
        backend,
        log_dir=log_dir / "cameras",
        auto_start=not args.no_auto_start_cameras,
    )
    sampler = DualCameraSampler(backend, fps=float(vr_config.get("camera_fps", 10.0)))
    receiver = None
    preview = None
    collection = None
    try:
        camera_outcomes = camera_manager.ensure()
        sampler.start()
        report = {
            "robot_ip": backend.ip,
            "motion_enabled": False,
            "camera_services": camera_outcomes,
            "quest_ports": ports.__dict__,
            "quest_apk": provenance["quest_apk"],
            "quest_apk_sha256": provenance["quest_apk_sha256"],
            "output": str(args.output.resolve()),
        }
        if args.inspect:
            print(json.dumps(report, indent=2, ensure_ascii=False))
            return
        if not args.enable_motion and not args.quest_smoke_test:
            parser.error(
                "select --inspect, --quest-smoke-test, or explicit --enable-motion"
            )
        receiver = QuestReceiver(args.host, ports)
        preview = QuestCameraPublisher(
            sampler,
            host=args.host,
            port=ports.camera,
            fps=float(vr_config.get("preview_fps", 10.0)),
        )
        receiver.start()
        preview.start()
        if args.quest_smoke_test:
            LOGGER.info(
                "Quest smoke test ready on %s; robot motion remains disabled",
                args.host,
            )
            report["quest_stream"] = probe_quest_stream(
                receiver,
                first_frame_timeout_s=args.quest_smoke_timeout_s,
                observation_s=args.quest_smoke_observation_s,
                stale_after_s=float(vr_config.get("quest_stale_s", 0.25)),
            )
            print(json.dumps(report, indent=2, ensure_ascii=False))
            return
        backend.set_motion_enabled(True)
        mapper = QuestPoseMapper(
            vr_config, gripper_max_width=backend._gripper_max_width
        )
        collection = VRCollectionSession(
            backend,
            sampler,
            receiver,
            mapper,
            task=args.task,
            session=session_name,
            collector=args.collector,
            task_id=args.task_id,
            output=args.output,
            provenance=provenance,
            control=vr_config,
        )
        collection.start()
        LOGGER.info(
            "Quest 3 ready on %s: keypoints=%d resolution=%d pause=%d camera=%d",
            args.host,
            ports.keypoints,
            ports.resolution,
            ports.pause,
            ports.camera,
        )
        LOGGER.info("Controls: r record, e end/hold, s save, d discard, q quit")
        period = 1.0 / collection.control_hz
        next_tick = time.monotonic()
        with TerminalKeys() as keys:
            running = True
            while running:
                running = collection.handle_keys(keys.read())
                if not running:
                    break
                collection.tick()
                next_tick += period
                delay = next_tick - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                elif delay < -period:
                    next_tick = time.monotonic()
    except KeyboardInterrupt:
        LOGGER.info("VR collection interrupted by operator")
    finally:
        try:
            if collection is not None:
                collection.close()
        finally:
            backend.close()
            if preview is not None:
                preview.close()
            if receiver is not None:
                receiver.close()
            sampler.close()
            camera_manager.close()


if __name__ == "__main__":
    main()
