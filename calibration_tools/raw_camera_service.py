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
"""Serve lossless RealSense frames for hand-eye calibration."""

from __future__ import annotations

import argparse
import base64
import json
import logging
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
from common import Record

# This process shares a host with the libfranka control loop.  PNG encoding is
# deliberately single-threaded so OpenCV cannot create a worker pool that
# competes with the 1 kHz control thread.
cv2.setNumThreads(1)
cv2.ocl.setUseOpenCL(False)

LOGGER = logging.getLogger(__name__)
ROLES = ("base", "d455", "wrist")


class Stream:
    """Own one RealSense pipeline and publish fresh frame snapshots."""

    def __init__(
        self,
        role: str,
        serial: str,
        width: int,
        height: int,
        fps: int,
        publish_fps: float = 10.0,
    ) -> None:
        """Start the color stream of one explicitly selected camera."""
        import pyrealsense2 as rs

        self.role, self.serial = role, serial
        self._publish_interval = 1.0 / publish_fps
        self.pipeline = rs.pipeline()
        self.align = rs.align(rs.stream.color)
        config = rs.config()
        config.enable_device(serial)
        config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
        config.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._raw: Record | None = None
        profile = self.pipeline.start(config)
        self.depth_scale = float(
            profile.get_device().first_depth_sensor().get_depth_scale()
        )
        try:
            self._thread = threading.Thread(target=self._capture, daemon=True)
            self._thread.start()
        except Exception:
            self.pipeline.stop()
            raise

    def _capture(self) -> None:
        """Publish lossless color images and intrinsic metadata for acquisition."""
        last_published = -float("inf")
        while not self._stop.is_set():
            try:
                frames = self.align.process(self.pipeline.wait_for_frames(3000))
                received = time.time()
                frame = frames.get_color_frame()
                depth_frame = frames.get_depth_frame()
                if not frame or not depth_frame:
                    continue
                now = time.monotonic()
                if now - last_published < self._publish_interval:
                    continue
                last_published = now
                image = np.asanyarray(frame.get_data()).copy()
                depth = np.asanyarray(depth_frame.get_data()).copy()
                intrinsics = frame.profile.as_video_stream_profile().get_intrinsics()
                ok, png = cv2.imencode(".png", image)
                if not ok:
                    raise ValueError("Cannot encode camera color frame")
                depth_ok, depth_png = cv2.imencode(".png", depth)
                if not depth_ok:
                    raise ValueError("Cannot encode camera depth frame")
                raw = {
                    "serial": self.serial,
                    "host_received_s": received,
                    "frame_number": frame.get_frame_number(),
                    "camera_timestamp_ms": frame.get_timestamp(),
                    "timestamp_domain": str(frame.get_frame_timestamp_domain()),
                    "width": intrinsics.width,
                    "height": intrinsics.height,
                    "K": [
                        [intrinsics.fx, 0, intrinsics.ppx],
                        [0, intrinsics.fy, intrinsics.ppy],
                        [0, 0, 1],
                    ],
                    "distortion_model": str(intrinsics.model),
                    "distortion": list(intrinsics.coeffs),
                    "rotate_deg": 0,
                    "optical_frame": f"{self.role}_color_optical_frame",
                    "depth_aligned_to_color": True,
                    "depth_scale": self.depth_scale,
                    "depth_png_b64": base64.b64encode(depth_png).decode(),
                    "png_b64": base64.b64encode(png).decode(),
                }
                with self._lock:
                    self._raw = raw
            except (RuntimeError, ValueError, cv2.error) as error:
                if not self._stop.is_set():
                    LOGGER.warning("Camera %s: %s", self.role, error)
                    self._stop.wait(0.2)

    def snapshot(self) -> Record:
        """Return a fresh immutable-by-convention snapshot or reject stale frames."""
        with self._lock:
            raw = self._raw
        if raw is None or not 0 <= time.time() - raw["host_received_s"] <= 0.5:
            raise ValueError("No fresh camera frame")
        return raw

    def close(self) -> None:
        """Stop the pipeline and join its capture thread."""
        self._stop.set()
        try:
            self.pipeline.stop()
        except RuntimeError as error:
            LOGGER.debug("Pipeline already stopped: %s", error)
        self._thread.join(timeout=4)


def make_handler(streams: dict[str, Stream]) -> type[BaseHTTPRequestHandler]:
    """Build the raw camera handler consumed by the collector."""

    class Handler(BaseHTTPRequestHandler):
        """Serve camera data from preexisting pipelines."""

        def do_GET(self) -> None:
            """Serve one fresh raw snapshot for the requested camera."""
            path = self.path.split("?", 1)[0]
            role = path.removeprefix("/raw/")
            if role not in streams or path != f"/raw/{role}":
                self.send_error(404, "Unknown camera endpoint")
                return
            try:
                raw = streams[role].snapshot()
            except ValueError as error:
                self.send_error(503, str(error))
                return
            body = json.dumps(raw, allow_nan=False).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, format: str, *args: object) -> None:
            """Route HTTP access messages to the module logger."""
            LOGGER.debug(format, *args)

    return Handler


def main() -> None:
    """Open only explicitly configured cameras and close them on every exit path."""
    parser = argparse.ArgumentParser(description=__doc__)
    for role in ROLES:
        parser.add_argument(f"--{role.replace('_', '-')}-serial")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=15)
    parser.add_argument("--publish-fps", type=float, default=10.0)
    args = parser.parse_args()
    devices = {
        role: getattr(args, role + "_serial")
        for role in ROLES
        if getattr(args, role + "_serial")
    }
    if not devices or len(set(devices.values())) != len(devices):
        parser.error(
            "Specify at least one camera, with a different serial for each role"
        )
    if min(args.width, args.height, args.fps) <= 0 or not 1 <= args.port <= 65535:
        parser.error("Image size and FPS must be positive; port must be 1..65535")
    if not 0 < args.publish_fps <= args.fps:
        parser.error("--publish-fps must be positive and no greater than --fps")
    logging.basicConfig(level=logging.INFO)
    streams: dict[str, Stream] = {}
    try:
        # Claim the port before opening devices; a duplicate launch must not steal
        # a camera stream from the process that already owns the HTTP endpoint.
        with ThreadingHTTPServer(
            ("127.0.0.1", args.port), make_handler(streams)
        ) as server:
            for role, serial in devices.items():
                streams[role] = Stream(
                    role, serial, args.width, args.height, args.fps, args.publish_fps
                )
            LOGGER.info("Camera service http://127.0.0.1:%d", args.port)
            server.serve_forever()
    except KeyboardInterrupt:
        LOGGER.info("Camera service stopped")
    finally:
        for stream in reversed(list(streams.values())):
            stream.close()


if __name__ == "__main__":
    main()
