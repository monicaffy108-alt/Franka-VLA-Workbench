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
"""Stationary ChArUco or checkerboard hand-eye acquisition."""

from __future__ import annotations

import argparse
import base64
import json
import logging
import re
import shlex
import shutil
import subprocess
import tempfile
import threading
import time
import urllib.request
from dataclasses import dataclass
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np
from camera_geometry import CameraGeometry
from common import (
    Record,
    check_camera,
    check_opencv,
    check_state,
    delta,
    transform,
    write_json,
)

LOGGER = logging.getLogger(__name__)


@dataclass(frozen=True)
class CaptureConfig:
    """Immutable camera, board, and read-only robot reader configuration."""

    arm: str
    camera_serial: str
    camera_url: str
    reader_command: tuple[str, ...]
    squares_x: int = 6
    squares_y: int = 8
    square_m: float = 0.025
    marker_m: float = 0.018
    dictionary: str = "DICT_4X4_100"
    calibration_mode: str = "eye_to_hand"
    board_type: str = "charuco"

    def __post_init__(self) -> None:
        """Reject invalid geometry and missing device configuration."""
        check_opencv()
        if self.arm not in ("left", "right", "single"):
            raise ValueError("Arm must be left, right, or single")
        if self.calibration_mode not in ("eye_to_hand", "eye_in_hand"):
            raise ValueError("Unknown calibration mode")
        if not self.camera_serial or not self.reader_command:
            raise ValueError("Camera serial and robot reader command are required")
        if self.board_type not in ("charuco", "checkerboard"):
            raise ValueError("Unknown board type")
        if min(self.squares_x, self.squares_y) < 3 or not (
            np.isfinite(self.square_m) and self.square_m > 0
        ):
            raise ValueError("Board requires at least 3 x 3 squares and square_m > 0")
        if self.board_type == "charuco" and not 0 < self.marker_m < self.square_m:
            raise ValueError(
                "Board requires at least 3 x 3 squares and 0 < marker_m < square_m"
            )
        if (self.squares_x - 1) * (self.squares_y - 1) < 15:
            raise ValueError("Board must provide at least 15 internal corners")
        if (
            self.board_type == "checkerboard"
            and self.squares_x % 2 == self.squares_y % 2
        ):
            raise ValueError(
                "Checkerboard needs one even and one odd square count to disambiguate orientation"
            )
        if self.board_type == "charuco" and not hasattr(cv2.aruco, self.dictionary):
            raise ValueError(f"Unknown ArUco dictionary: {self.dictionary}")

    @property
    def board_metadata(self) -> Record:
        """Serializable board geometry in meters."""
        metadata = {
            "type": self.board_type,
            "squares": [self.squares_x, self.squares_y],
            "square_m": self.square_m,
        }
        if self.board_type == "checkerboard":
            return {
                **metadata,
                "inner_corners": [self.squares_x - 1, self.squares_y - 1],
                "origin": "first inner corner with black outer diagonal square",
            }
        return {
            **metadata,
            "marker_m": self.marker_m,
            "dictionary": self.dictionary,
            "legacy": False,
        }


class Collector:
    """Own acquisition state without mutating other imported modules."""

    def __init__(self, config: CaptureConfig, root: Path) -> None:
        """Initialize an isolated session; hardware is read only on request."""
        self.config = config
        self.root = root
        self.pose_key = f"T_{config.arm}_base_ee"
        self.samples: list[Record] = []
        self.reference: Record | None = None
        self.next_index = 1
        self.last: Record = {}
        self.lock = threading.Lock()
        if config.board_type == "checkerboard":
            return
        dictionary = cv2.aruco.getPredefinedDictionary(
            getattr(cv2.aruco, config.dictionary)
        )
        self.board = cv2.aruco.CharucoBoard(
            (config.squares_x, config.squares_y),
            config.square_m,
            config.marker_m,
            dictionary,
        )
        self.board.setLegacyPattern(False)

    def detect_points(
        self,
        image: np.ndarray,
        K: np.ndarray | None = None,
        dist: np.ndarray | None = None,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, int]:
        """Return board/image correspondences and annotations for the selected board."""
        if self.config.board_type == "checkerboard":
            return self.detect_checkerboard(image)
        params = cv2.aruco.CharucoParameters()
        if K is not None:
            params.cameraMatrix, params.distCoeffs = K, dist
        cc, ci, _, mi = cv2.aruco.CharucoDetector(self.board, params).detectBoard(image)
        if ci is None or len(ci) < 15 or self.board.checkCharucoCornersCollinear(ci):
            raise ValueError("Need at least 15 non-collinear ChArUco corners")
        obj, img = self.board.matchImagePoints(cc, ci)
        cv2.aruco.drawDetectedCornersCharuco(image, cc, ci)
        return obj, img, ci.flatten(), cc.reshape(-1, 2), 0 if mi is None else len(mi)

    def detect_checkerboard(
        self, image: np.ndarray
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, int]:
        """Detect all inner corners with a color-anchored, repeatable board origin."""
        nx, ny = self.config.squares_x - 1, self.config.squares_y - 1
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        found, corners = cv2.findChessboardCorners(
            gray,
            (nx, ny),
            cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE,
        )
        if found:
            corners = cv2.cornerSubPix(
                gray,
                corners,
                (5, 5),
                (-1, -1),
                (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 40, 0.001),
            )
        else:
            found, corners = cv2.findChessboardCornersSB(
                gray,
                (nx, ny),
                cv2.CALIB_CB_NORMALIZE_IMAGE
                | cv2.CALIB_CB_EXHAUSTIVE
                | cv2.CALIB_CB_ACCURACY,
            )
        if not found or corners is None or len(corners) != nx * ny:
            raise ValueError(f"Need the full {nx} x {ny} inner-corner checkerboard")
        grid = np.mgrid[0:nx, 0:ny].T.reshape(-1, 2).astype(np.float32)
        homography, _ = cv2.findHomography(grid, corners.reshape(-1, 2))
        if homography is None:
            raise ValueError("Cannot determine checkerboard orientation")
        # With mixed even/odd square counts, a 180-degree reversal swaps these
        # colors. Anchor to black so target2cam uses the same board in every view.
        centers = cv2.perspectiveTransform(
            np.array([[[-0.5, -0.5], [0.5, -0.5]]], dtype=np.float32),
            homography,
        ).reshape(2, 2)
        levels = []
        for x, y in centers:
            if not (2 <= x < gray.shape[1] - 2 and 2 <= y < gray.shape[0] - 2):
                raise ValueError("Keep the entire checkerboard and its border visible")
            levels.append(
                float(cv2.getRectSubPix(gray, (5, 5), (float(x), float(y))).mean())
            )
        if abs(levels[0] - levels[1]) < 30:
            raise ValueError("Checkerboard orientation contrast too low; avoid glare")
        if levels[0] > levels[1]:
            corners = corners[::-1].copy()
        obj = np.zeros((nx * ny, 1, 3), np.float32)
        obj[:, 0, :2] = grid * self.config.square_m
        cv2.drawChessboardCorners(image, (nx, ny), corners, True)
        return obj, corners, np.arange(nx * ny), corners.reshape(-1, 2), 0

    def delete_sample(self, index: int) -> Record:
        """Exclude a selected sample, preserving its files for manual recovery."""
        if type(index) is not int or index < 1:
            raise ValueError("Sample index must be a positive integer")
        sample = next((s for s in self.samples if s["index"] == index), None)
        if sample is None:
            raise ValueError(f"No active sample with index {index}")
        source = self.root / f"sample_{index:03d}"
        destination = self.root / "excluded" / source.name
        if destination.exists():
            raise FileExistsError(f"Excluded sample already exists: {destination}")
        destination.parent.mkdir(exist_ok=True)
        source.rename(destination)
        self.samples.remove(sample)
        LOGGER.info("Excluded sample %d; files retained at %s", index, destination)
        return {
            "deleted": True,
            "index": index,
            "count": len(self.samples),
            "archived": str(destination),
        }

    def read_state(self) -> Record:
        """Run the configured readOnce probe with a bounded local timeout."""
        result = subprocess.run(
            self.config.reader_command,
            capture_output=True,
            text=True,
            timeout=15,
            check=True,
        )
        state = json.loads(result.stdout)
        check_state(state)
        return state

    def sample(self) -> Record:
        """Acquire one stationary pose/image pair and persist it after validation."""
        start = time.time()
        before = self.read_state()
        boundary = time.time()
        # Wait for a frame whose host receipt is later than the first read completed.
        time.sleep(0.15)
        with urllib.request.urlopen(self.config.camera_url, timeout=5) as r:
            camera = json.load(r)
        if camera["serial"] != self.config.camera_serial:
            raise ValueError("相机序列号不匹配")
        if (
            not boundary < camera["host_received_s"] <= time.time()
            or time.time() - camera["host_received_s"] > 0.3
        ):
            raise ValueError("相机帧时间不在当前采样窗口内")
        after = self.read_state()
        a, b = transform(before), transform(after)
        drift_m, drift_rad = delta(a, b)
        if drift_m > 0.001 or drift_rad > 0.005:
            raise ValueError(
                f"采样期间位姿变化过大：{drift_m * 1000:.2f} mm, {np.degrees(drift_rad):.2f} deg"
            )
        if time.time() - start > 3:
            raise ValueError("采样窗口超过 3 秒，请检查网络后重试")
        if before["F_T_EE"] != after["F_T_EE"]:
            raise ValueError("末端坐标定义在采样期间发生变化")
        if self.reference is not None and not np.allclose(
            before["F_T_EE"],
            self.reference["robot_before"]["F_T_EE"],
            atol=1e-8,
            rtol=0,
        ):
            raise ValueError("末端坐标定义与先前样本不同")
        for old in self.samples:
            dm, dr = delta(a, np.array(old[self.pose_key]))
            if dm < 0.005 and dr < np.deg2rad(5):
                raise ValueError("与已有姿态过于接近，请改变姿态后采集；不要重复点击")
        check_camera(camera, self.reference["camera"] if self.reference else camera)
        png = base64.b64decode(camera.pop("png_b64"), validate=True)
        im = cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_COLOR)
        if im is None or im.shape[:2] != (camera["height"], camera["width"]):
            raise ValueError(
                "Image decoding failed or dimensions do not match metadata"
            )
        geometry = CameraGeometry(camera)
        # ChArUco refinement cannot consume inverse Brown-Conrady coefficients.
        obj, img, point_ids, points_px, marker_count = self.detect_points(
            im,
            None
            if geometry.inverse or geometry.pixel_transform != "identity"
            else geometry.K,
            None
            if geometry.inverse or geometry.pixel_transform != "identity"
            else geometry.dist,
        )
        n = len(img)
        ok, rv, tv = cv2.solvePnP(
            obj, geometry.pnp_points(img), geometry.K, geometry.pnp_dist
        )
        if not ok:
            raise ValueError("PnP 求解失败")
        rot = cv2.Rodrigues(rv)[0]
        if np.min((obj.reshape(-1, 3) @ rot.T + tv.reshape(3))[:, 2]) <= 0:
            raise ValueError("PnP 棋盘位于相机后方")
        proj = geometry.project(obj, rv, tv)
        rms = float(
            np.sqrt(
                np.mean(np.sum((proj.reshape(-1, 2) - img.reshape(-1, 2)) ** 2, axis=1))
            )
        )
        if not np.isfinite(rms) or rms > 1:
            raise ValueError(f"重投影 RMS {rms:.3f} px 超过 1 px")
        t = np.eye(4)
        t[:3, :3] = rot
        t[:3, 3] = tv.ravel()
        record = {
            "index": self.next_index,
            "host_start_s": start,
            "host_end_s": time.time(),
            "robot_before": before,
            "robot_after": after,
            "camera": camera,
            self.pose_key: a.tolist(),
            "T_camera_board": t.tolist(),
            "arm": self.config.arm,
            "calibration_mode": self.config.calibration_mode,
            "point_ids": point_ids.tolist(),
            "points_px": points_px.tolist(),
            "corners": n,
            "markers": marker_count,
            "reprojection_rms_px": rms,
            "drift_m": drift_m,
            "drift_rad": drift_rad,
            "board": self.config.board_metadata,
            "convention": "T_A_B maps B to A; ee is Franka O_T_EE, not an assumed Robotiq fingertip TCP",
            "sampling": "stationary bracketed reads; not hardware synchronized",
        }
        self.root.mkdir(parents=True, exist_ok=True)
        folder = self.root / f"sample_{record['index']:03d}"
        temporary = Path(tempfile.mkdtemp(prefix=".sample_", dir=self.root))
        try:
            (temporary / "color.png").write_bytes(png)
            geometry.draw_axes(im, rv, tv, 0.05)
            if not cv2.imwrite(str(temporary / "annotated.png"), im):
                raise OSError("Failed to write annotated image")
            write_json(temporary / "sample.json", record)
            if folder.exists():
                raise FileExistsError(f"Sample directory already exists: {folder}")
            temporary.rename(folder)
        finally:
            if temporary.exists():
                shutil.rmtree(temporary)
        self.samples.append(record)
        if self.reference is None:
            self.reference = record
        self.next_index += 1
        return {
            "accepted": True,
            "count": len(self.samples),
            "corners": n,
            "reprojection_rms_px": round(rms, 3),
            "saved": str(folder),
        }

    def status(self) -> Record:
        """Return the current session count and last acquisition result."""
        return {
            "count": len(self.samples),
            "session": str(self.root),
            "last": self.last,
            "samples": [
                {
                    "index": sample["index"],
                    "corners": sample["corners"],
                    "reprojection_rms_px": round(sample["reprojection_rms_px"], 3),
                }
                for sample in self.samples
            ],
        }

    def preview(self) -> bytes:
        """Return a fresh annotated JPEG without recording a calibration sample."""
        with urllib.request.urlopen(self.config.camera_url, timeout=3) as response:
            camera = json.load(response)
        if (
            camera["serial"] != self.config.camera_serial
            or not 0 <= time.time() - camera["host_received_s"] <= 1
        ):
            raise ValueError("Wrong camera or stale frame")
        image = cv2.imdecode(
            np.frombuffer(base64.b64decode(camera["png_b64"], validate=True), np.uint8),
            cv2.IMREAD_COLOR,
        )
        if image is None:
            raise ValueError("Camera image cannot be decoded")
        try:
            self.detect_points(image)
        except ValueError as error:
            cv2.putText(
                image,
                str(error),
                (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 0, 255),
                1,
            )
        ok, encoded = cv2.imencode(".jpg", image)
        if not ok:
            raise ValueError("Preview cannot be encoded")
        return encoded.tobytes()


def make_handler(collector: Collector) -> type[BaseHTTPRequestHandler]:
    """Build a request handler bound to one collector instance."""

    class Handler(BaseHTTPRequestHandler):
        """Serve previews and serialize sampling requests."""

        def reply(self, code: int, body: bytes, kind: str = "application/json") -> None:
            """Send an uncached response with an explicit body size."""
            try:
                self.send_response(code)
                self.send_header("Content-Type", kind)
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                # A closed browser request cannot receive an error response either.
                self.close_connection = True
                LOGGER.debug("Client disconnected while receiving %s", self.path)

        def do_GET(self) -> None:
            """Serve the session page, status, or camera preview."""
            if self.path == "/":
                page = Path(__file__).with_suffix(".html").read_bytes()
                fixture_instruction = (
                    b"Fix the wrist camera rigidly; secure the checkerboard flat on the table."
                    if collector.config.calibration_mode == "eye_in_hand"
                    else b"Fix the checkerboard to the end effector and the camera to its stationary mount."
                )
                self.reply(
                    200,
                    page.replace(b"{{FIXTURE_INSTRUCTION}}", fixture_instruction),
                    "text/html; charset=utf-8",
                )
            elif self.path == "/status":
                with collector.lock:
                    status = collector.status()
                self.reply(200, json.dumps(status, allow_nan=False).encode())
            elif match := re.fullmatch(r"/samples/([0-9]+)/annotated\.png", self.path):
                index = int(match[1])
                with collector.lock:
                    if not any(s["index"] == index for s in collector.samples):
                        self.send_error(404)
                        return
                    try:
                        data = (
                            collector.root / f"sample_{index:03d}" / "annotated.png"
                        ).read_bytes()
                    except OSError as error:
                        self.reply(503, json.dumps({"error": str(error)}).encode())
                        return
                self.reply(200, data, "image/png")
            elif self.path.startswith("/frame.jpg"):
                try:
                    frame = collector.preview()
                except (ValueError, OSError, cv2.error, KeyError) as error:
                    self.reply(503, json.dumps({"error": str(error)}).encode())
                else:
                    self.reply(200, frame, "image/jpeg")
            else:
                self.send_error(404)

        def do_POST(self) -> None:
            """Serialize sample capture and recoverable exclusion."""
            deletion = re.fullmatch(r"/samples/([0-9]+)/delete", self.path)
            if self.path != "/sample" and deletion is None:
                self.send_error(404)
                return
            if not collector.lock.acquire(blocking=False):
                self.reply(409, b'{"error":"sample operation in progress"}')
                return
            try:
                try:
                    collector.last = (
                        collector.delete_sample(int(deletion[1]))
                        if deletion
                        else collector.sample()
                    )
                    code = 200
                except (
                    ValueError,
                    OSError,
                    KeyError,
                    cv2.error,
                    subprocess.SubprocessError,
                ) as error:
                    LOGGER.warning("Sample operation rejected: %s", error)
                    collector.last = {"accepted": False, "error": str(error)}
                    code = 422
                self.reply(code, json.dumps(collector.last, allow_nan=False).encode())
            finally:
                collector.lock.release()

        def log_message(self, format: str, *args: object) -> None:
            """Route HTTP access messages to the module logger."""
            LOGGER.debug(format, *args)

    return Handler


def add_arguments(parser: argparse.ArgumentParser) -> None:
    """Add device, calibration mode, and calibration board options."""
    parser.add_argument("--arm", choices=("left", "right", "single"), required=True)
    parser.add_argument("--camera-serial", required=True)
    parser.add_argument("--camera-url", required=True, help="Raw camera JSON endpoint")
    parser.add_argument(
        "--reader", required=True, help="Path to read_franka_state on the reader host"
    )
    parser.add_argument("--robot-ip", required=True)
    parser.add_argument("--ssh-host", help="SSH alias; omit to run the reader locally")
    parser.add_argument(
        "--library-dir",
        help="Optional libfranka shared-library directory on the reader host",
    )
    parser.add_argument("--output", type=Path)
    parser.add_argument("--port", type=int, default=8767)
    parser.add_argument(
        "--profile",
        choices=("d405",),
        help="D405 wrist preset: eye_in_hand, 8 x 11 checker squares, 29 mm per square",
    )
    parser.add_argument(
        "--squares-x", type=int, help="Number of squares, not inner corners, along X"
    )
    parser.add_argument("--board", choices=("charuco", "checkerboard"))
    parser.add_argument(
        "--squares-y", type=int, help="Number of squares, not inner corners, along Y"
    )
    parser.add_argument("--square-m", type=float, help="Physical square side in meters")
    parser.add_argument("--marker-m", type=float, default=0.018)
    parser.add_argument("--dictionary", default="DICT_4X4_100")
    parser.add_argument("--mode", choices=("eye_to_hand", "eye_in_hand"))


def build_config(args: argparse.Namespace) -> CaptureConfig:
    """Resolve board presets and construct an explicitly quoted reader command."""
    # Explicit board/mode options override the preset; device selection stays explicit.
    defaults = {
        "squares_x": 6,
        "squares_y": 8,
        "square_m": 0.025,
        "mode": "eye_to_hand",
        "board": "charuco",
    }
    if args.profile == "d405":
        defaults.update(
            squares_x=8,
            squares_y=11,
            square_m=0.029,
            mode="eye_in_hand",
            board="checkerboard",
        )
    options = {
        key: default if getattr(args, key) is None else getattr(args, key)
        for key, default in defaults.items()
    }
    command = [args.reader, args.robot_ip]
    if args.library_dir:
        command = ["env", f"LD_LIBRARY_PATH={args.library_dir}", *command]
    if args.ssh_host:
        if args.ssh_host.startswith("-"):
            raise ValueError("SSH host cannot start with an option prefix")
        command = [
            "ssh",
            "-o",
            "BatchMode=yes",
            "-o",
            "ConnectTimeout=5",
            args.ssh_host,
            shlex.join(["timeout", "10", *command]),
        ]
    return CaptureConfig(
        args.arm,
        args.camera_serial,
        args.camera_url,
        tuple(command),
        options["squares_x"],
        options["squares_y"],
        options["square_m"],
        args.marker_m,
        args.dictionary,
        options["mode"],
        options["board"],
    )


def serve(collector: Collector, port: int) -> None:
    """Serve a local-only collector and release the socket on shutdown."""
    if not 1 <= port <= 65535:
        raise ValueError("Port must be between 1 and 65535")
    with ThreadingHTTPServer(("127.0.0.1", port), make_handler(collector)) as server:
        LOGGER.info("Session %s; collector http://127.0.0.1:%d", collector.root, port)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            LOGGER.info("Collector stopped")


def main() -> None:
    """Run a configured collector; imports never open hardware or create files."""
    parser = argparse.ArgumentParser(description=__doc__)
    add_arguments(parser)
    args = parser.parse_args()
    config = build_config(args)
    root = args.output or Path(__file__).resolve().parent / "sessions" / (
        datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        + f"_{config.arm}_{config.calibration_mode}"
    )
    if root.exists():
        parser.error("Output directory already exists; use a new session directory")
    logging.basicConfig(level=logging.INFO)
    serve(Collector(config, root), args.port)


if __name__ == "__main__":
    main()
