# Copyright 2026 The RPent Authors. Apache-2.0.
"""Owned camera services, paired RGB-D sampling, and Quest preview streaming."""

from __future__ import annotations

import errno
import io
import os
import signal
import subprocess
import sys
import threading
import time
import urllib.error
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Any
from urllib.parse import urlsplit

import numpy as np
from PIL import Image, ImageDraw

from robots.franka.native_backend import NativeBackend

ROOT = Path(__file__).resolve().parents[2]


@dataclass(frozen=True)
class CameraSample:
    """One decoded RGB-D frame with host and device timing metadata."""

    rgb: np.ndarray
    depth_m: np.ndarray
    receive_monotonic_s: float
    ready_monotonic_s: float
    source_time_s: float | None
    source_clock: str
    frame_id: int
    contract: dict[str, Any]


def resize_with_pad(image: np.ndarray, height: int, width: int) -> np.ndarray:
    """Resize an RGB image without changing its aspect ratio."""
    rgb = np.asarray(image, dtype=np.uint8)
    if rgb.ndim != 3 or rgb.shape[2] != 3:
        raise ValueError("camera image must be HWC uint8 RGB")
    current_height, current_width = rgb.shape[:2]
    ratio = max(current_width / width, current_height / height)
    new_width = max(1, int(round(current_width / ratio)))
    new_height = max(1, int(round(current_height / ratio)))
    resized = np.asarray(
        Image.fromarray(rgb).resize((new_width, new_height), Image.Resampling.BILINEAR)
    )
    canvas = np.zeros((height, width, 3), dtype=np.uint8)
    y = (height - new_height) // 2
    x = (width - new_width) // 2
    canvas[y : y + new_height, x : x + new_width] = resized
    return canvas


class CameraServiceManager:
    """Start only missing local services and stop only owned subprocesses."""

    def __init__(
        self,
        backend: NativeBackend,
        *,
        log_dir: Path,
        auto_start: bool = True,
    ) -> None:
        self.backend = backend
        self.log_dir = Path(log_dir)
        self.auto_start = auto_start
        self._owned: list[tuple[str, subprocess.Popen, Any]] = []

    @staticmethod
    def _is_refused(error: BaseException) -> bool:
        return bool(
            isinstance(error, urllib.error.URLError)
            and isinstance(error.reason, OSError)
            and error.reason.errno == errno.ECONNREFUSED
        )

    def _camera_command(self, role: str) -> list[str]:
        parsed = urlsplit(self.backend.camera_urls[role])
        if parsed.scheme != "http" or parsed.hostname not in {"127.0.0.1", "localhost"}:
            raise ValueError(
                "VR collection camera services must use loopback HTTP URLs"
            )
        port = parsed.port or 80
        calibration = self.backend._camera_calibrations.get(role, {})
        contract = dict(calibration.get("contract", {}))
        width = int(contract.get("width", 640))
        height = int(contract.get("height", 360 if role == "external" else 480))
        device_name = self.backend._camera_roles.get(role)
        if device_name is None:
            raise ValueError(f"Camera role {role!r} has no configured device")
        serial = self.backend._camera_serials[device_name]
        if role == "external":
            if parsed.path != "/raw/base":
                raise ValueError("Kinect URL must end in /raw/base")
            executable = ROOT / "build/calibration_tools/kinect_camera_service"
            if not executable.is_file():
                raise RuntimeError(f"Kinect camera service is not built: {executable}")
            return [
                str(executable),
                "--serial",
                serial,
                "--port",
                str(port),
                "--width",
                str(width),
                "--height",
                str(height),
                "--publish-fps",
                "10",
                "--rotate-deg",
                str(int(contract.get("rotate_deg", 0))),
            ]
        if role == "wrist":
            if parsed.path != "/raw/wrist":
                raise ValueError("D405 URL must end in /raw/wrist")
            return [
                sys.executable,
                str(ROOT / "calibration_tools/raw_camera_service.py"),
                "--wrist-serial",
                serial,
                "--port",
                str(port),
                "--width",
                str(width),
                "--height",
                str(height),
                "--fps",
                "15",
                "--publish-fps",
                "10",
            ]
        raise ValueError(f"Unsupported VR camera role: {role}")

    def _spawn(self, role: str) -> None:
        self.log_dir.mkdir(parents=True, exist_ok=True)
        log = (self.log_dir / f"{role}.log").open("ab")
        try:
            process = subprocess.Popen(
                self._camera_command(role),
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        except BaseException:
            log.close()
            raise
        self._owned.append((role, process, log))

    def ensure(self, *, timeout_s: float = 20.0) -> dict[str, str]:
        """Reuse healthy endpoints or start services after connection refusal."""
        outcomes: dict[str, str] = {}
        try:
            for role in ("external", "wrist"):
                try:
                    self.backend.camera_frame(role)
                except BaseException as exc:
                    if not self.auto_start or not self._is_refused(exc):
                        raise RuntimeError(
                            f"Camera endpoint {role} is unavailable and was not replaced: {exc}"
                        ) from exc
                    self._spawn(role)
                    outcomes[role] = "started"
                else:
                    outcomes[role] = "borrowed"
            deadline = time.monotonic() + timeout_s
            pending = set(outcomes)
            last_errors: dict[str, str] = {}
            while pending and time.monotonic() < deadline:
                for role in tuple(pending):
                    try:
                        self.backend.camera_frame(role)
                    except BaseException as exc:
                        last_errors[role] = str(exc)
                        if outcomes[role] == "started":
                            process = next(
                                process
                                for owned_role, process, _ in self._owned
                                if owned_role == role
                            )
                            if process.poll() is not None:
                                raise RuntimeError(
                                    f"Owned {role} camera service exited with code {process.returncode}"
                                )
                    else:
                        pending.remove(role)
                if pending:
                    time.sleep(0.15)
            if pending:
                detail = "; ".join(
                    f"{role}: {last_errors.get(role, 'waiting for first frame')}"
                    for role in sorted(pending)
                )
                raise TimeoutError(f"Camera services did not become ready: {detail}")
            return outcomes
        except BaseException:
            self.close()
            raise

    def close(self) -> None:
        for _, process, log in reversed(self._owned):
            try:
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGINT)
                    try:
                        process.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        process.terminate()
                        try:
                            process.wait(timeout=2)
                        except subprocess.TimeoutExpired:
                            process.kill()
                            process.wait(timeout=2)
            except ProcessLookupError:
                pass
            finally:
                log.close()
        self._owned.clear()


class DualCameraSampler:
    """Continuously decode and pair the calibrated Kinect and D405 streams."""

    def __init__(self, backend: NativeBackend, *, fps: float = 10.0) -> None:
        if not np.isfinite(fps) or fps <= 0:
            raise ValueError("camera sampler FPS must be positive")
        self.backend = backend
        self.period_s = 1.0 / fps
        self._history: dict[str, deque[CameraSample]] = {
            "main": deque(maxlen=8),
            "wrist": deque(maxlen=8),
        }
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._error: str | None = None

    @staticmethod
    def _decode(
        backend: NativeBackend, role: str, encoded: bytes, metadata: dict[str, Any]
    ) -> CameraSample:
        wall_now = time.time()
        monotonic_now = time.monotonic()
        host_received = float(metadata["host_received_s"])
        age = wall_now - host_received
        if not np.isfinite(age) or not 0 <= age <= 0.5:
            raise ValueError(f"{role} camera frame is stale or from the future")
        receive_monotonic = monotonic_now - age
        rgb = np.asarray(Image.open(io.BytesIO(encoded)).convert("RGB")).copy()
        depth = backend._decode_depth_m(metadata).astype(np.float32, copy=False)
        ready = time.monotonic()
        source_time = metadata.get("camera_timestamp_ms")
        source_time_s = None if source_time is None else float(source_time) * 0.001
        source_clock = str(metadata.get("timestamp_domain") or "unavailable")
        contract_keys = (
            "serial",
            "width",
            "height",
            "K",
            "distortion_model",
            "distortion",
            "rotate_deg",
            "optical_frame",
            "depth_aligned_to_color",
            "depth_scale",
        )
        contract = {key: metadata.get(key) for key in contract_keys}
        return CameraSample(
            rgb=rgb,
            depth_m=depth,
            receive_monotonic_s=receive_monotonic,
            ready_monotonic_s=ready,
            source_time_s=source_time_s,
            source_clock=source_clock,
            frame_id=int(metadata.get("frame_number", -1)),
            contract=contract,
        )

    def start(self, *, timeout_s: float = 10.0) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(
            target=self._run, name="rpent-dual-camera", daemon=True
        )
        self._thread.start()
        deadline = time.monotonic() + timeout_s
        last_error: Exception | None = None
        while time.monotonic() < deadline:
            try:
                self.latest_pair(max_age_s=0.5, max_skew_s=0.15)
                return
            except ValueError as exc:
                last_error = exc
                if self._error:
                    last_error = RuntimeError(self._error)
                time.sleep(0.05)
        self.close()
        raise TimeoutError(f"Dual-camera sampler did not become ready: {last_error}")

    def _run(self) -> None:
        next_capture = time.monotonic()
        while not self._stop.is_set():
            try:
                captured: dict[str, CameraSample] = {}
                for view, role in (("main", "external"), ("wrist", "wrist")):
                    encoded, metadata = self.backend.camera_frame(role)
                    captured[view] = self._decode(self.backend, role, encoded, metadata)
                with self._lock:
                    for view, sample in captured.items():
                        self._history[view].append(sample)
                    self._error = None
            except BaseException as exc:
                with self._lock:
                    self._error = str(exc)
            next_capture += self.period_s
            delay = next_capture - time.monotonic()
            if delay < -self.period_s:
                next_capture = time.monotonic()
                delay = 0
            if self._stop.wait(max(0, delay)):
                break

    @staticmethod
    def _best_pair(
        main: list[CameraSample],
        wrist: list[CameraSample],
        *,
        now: float,
        max_age_s: float,
        max_skew_s: float,
    ) -> tuple[CameraSample, CameraSample]:
        pairs = [
            (first, second)
            for first in main
            for second in wrist
            if 0 <= now - first.receive_monotonic_s <= max_age_s
            and 0 <= now - second.receive_monotonic_s <= max_age_s
            and first.ready_monotonic_s <= now
            and second.ready_monotonic_s <= now
            and abs(first.receive_monotonic_s - second.receive_monotonic_s)
            <= max_skew_s
        ]
        if not pairs:
            raise ValueError("No fresh Kinect/D405 pair is within the skew limit")
        return max(
            pairs,
            key=lambda pair: (
                min(pair[0].receive_monotonic_s, pair[1].receive_monotonic_s),
                -abs(pair[0].receive_monotonic_s - pair[1].receive_monotonic_s),
            ),
        )

    def latest_pair(
        self,
        *,
        max_age_s: float = 0.2,
        max_skew_s: float = 0.08,
        reference_monotonic_s: float | None = None,
    ) -> dict[str, CameraSample]:
        now = (
            time.monotonic()
            if reference_monotonic_s is None
            else float(reference_monotonic_s)
        )
        if not np.isfinite(now):
            raise ValueError("Camera-pair reference time must be finite")
        with self._lock:
            main = list(self._history["main"])
            wrist = list(self._history["wrist"])
            error = self._error
        if not main or not wrist:
            raise ValueError(error or "Waiting for both camera streams")
        first, second = self._best_pair(
            main,
            wrist,
            now=now,
            max_age_s=max_age_s,
            max_skew_s=max_skew_s,
        )
        return {"main": first, "wrist": second}

    def recording_payload(
        self, *, reference_monotonic_s: float | None = None
    ) -> dict[str, Any]:
        """Return the freshest pair fully available by one observation time."""
        pair = self.latest_pair(reference_monotonic_s=reference_monotonic_s)
        frames = {
            name: (resize_with_pad(sample.rgb, 224, 224), sample.receive_monotonic_s)
            for name, sample in pair.items()
        }
        metadata = {
            name: {
                "receive_monotonic_s": sample.receive_monotonic_s,
                "ready_monotonic_s": sample.ready_monotonic_s,
                "source_time_s": sample.source_time_s,
                "source_clock": sample.source_clock,
                "frame_id": sample.frame_id,
            }
            for name, sample in pair.items()
        }
        return {
            "frames": frames,
            "depths": {name: sample.depth_m.copy() for name, sample in pair.items()},
            "camera_metadata": metadata,
            "camera_contracts": {
                name: dict(sample.contract) for name, sample in pair.items()
            },
        }

    def preview_jpeg(self) -> bytes:
        pair = self.latest_pair(max_age_s=0.5, max_skew_s=0.15)
        canvas = Image.new("RGB", (640, 360), color=(0, 0, 0))
        draw = ImageDraw.Draw(canvas)
        for index, (name, label) in enumerate(
            (("main", "Kinect external"), ("wrist", "D405 wrist"))
        ):
            panel = Image.fromarray(resize_with_pad(pair[name].rgb, 360, 320))
            x = index * 320
            canvas.paste(panel, (x, 0))
            draw.rectangle((x, 0, x + 319, 24), fill=(0, 0, 0))
            draw.text((x + 8, 6), label, fill=(255, 255, 255))
        output = io.BytesIO()
        canvas.save(output, format="JPEG", quality=75, optimize=False)
        return output.getvalue()

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=3)
            self._thread = None


class QuestCameraPublisher:
    """Publish the paired preview in the byte format expected by the Quest APK."""

    def __init__(
        self, sampler: DualCameraSampler, *, host: str, port: int, fps: float = 10.0
    ) -> None:
        import zmq

        self.sampler = sampler
        self.period_s = 1.0 / fps
        self._zmq = zmq
        self._context = zmq.Context()
        self._socket = self._context.socket(zmq.PUB)
        self._socket.setsockopt(zmq.SNDHWM, 1)
        self._socket.setsockopt(zmq.LINGER, 0)
        self._socket.bind(f"tcp://{host}:{port}")
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(
            target=self._run, name="rpent-quest-camera", daemon=True
        )
        self._thread.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            started = time.monotonic()
            try:
                self._socket.send(self.sampler.preview_jpeg())
            except (ValueError, self._zmq.ZMQError):
                if self._stop.is_set():
                    return
            self._stop.wait(max(0, self.period_s - (time.monotonic() - started)))

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2)
            self._thread = None
        self._socket.close(linger=0)
        self._context.term()
