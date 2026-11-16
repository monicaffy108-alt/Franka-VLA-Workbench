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
"""Start a missing local raw-camera service without taking over existing owners."""

from __future__ import annotations

import base64
import errno
import json
import logging
import math
import signal
import socket
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path

import cv2
import numpy as np
from common import check_camera

LOGGER = logging.getLogger(__name__)
SERVICE = Path(__file__).with_name("raw_camera_service.py")
KINECT_SERVICE = (
    Path(__file__).resolve().parents[1]
    / "build/calibration_tools/kinect_camera_service"
)


class CameraServiceStartup:
    """Own only the camera subprocess started by this workbench instance."""

    def __init__(
        self,
        url: str,
        serial: str,
        reference: dict | None = None,
        timeout_s: float = 15,
        auto_start: bool = True,
        backend: str = "realsense",
    ):
        if backend not in ("realsense", "kinect2"):
            raise ValueError("Unsupported camera backend")
        self.backend = backend
        self.url, self.serial, self.reference = url, serial, reference
        self.timeout_s, self.auto_start = timeout_s, auto_start
        self.process = None
        self.log_path = None
        self.log = None
        self.outcome = {"state": "unchecked", "owned": False}
        # Local service probes must not be redirected through environment proxies.
        self.opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    def probe(self, timeout: float = 2) -> dict:
        """Verify camera identity, actual image and freshness, not just HTTP status."""
        with self.opener.open(self.url, timeout=timeout) as response:
            camera = json.load(response)
        if not isinstance(camera, dict) or camera.get("serial") != self.serial:
            raise ValueError(f"相机接口序列号不匹配，预期 {self.serial}")
        received = camera.get("host_received_s")
        if (
            not isinstance(received, (int, float))
            or not math.isfinite(received)
            or not 0 <= time.time() - received <= 1
        ):
            raise ValueError("相机接口没有新鲜图像")
        check_camera(camera, self.reference or camera)
        image = cv2.imdecode(
            np.frombuffer(base64.b64decode(camera["png_b64"], validate=True), np.uint8),
            cv2.IMREAD_COLOR,
        )
        if image is None or image.shape[:2] != (camera["height"], camera["width"]):
            raise ValueError("相机图像无效或尺寸不匹配")
        return camera

    def _local_port(self) -> int | None:
        parsed = urllib.parse.urlsplit(self.url)
        if (
            parsed.scheme != "http"
            or parsed.hostname not in ("127.0.0.1", "localhost")
            or parsed.path != "/raw/base"
            or parsed.query
            or parsed.fragment
            or parsed.username
            or parsed.password
        ):
            return None
        return parsed.port or 80

    def _publish(self, state: str, message: str) -> dict:
        self.outcome = {
            "state": state,
            "message": message,
            "owned": self.process is not None,
            "log_path": str(self.log_path) if self.log_path else None,
        }
        LOGGER.info("Camera startup: %s", message)
        return dict(self.outcome)

    def ensure(self) -> dict:
        """Reuse healthy services; spawn only after a refused local base endpoint."""
        try:
            self.probe()
        except urllib.error.HTTPError as error:
            # An existing listener owns this port, including a starting/stale service.
            return self._publish(
                "unavailable",
                f"相机端口已有服务但返回 HTTP {error.code}；未抢占或重启该服务",
            )
        except urllib.error.URLError as error:
            if (
                not isinstance(error.reason, OSError)
                or error.reason.errno != errno.ECONNREFUSED
            ):
                return self._publish(
                    "unavailable", f"相机接口连接异常；未自动启动另一进程：{error}"
                )
        except (ValueError, KeyError, TypeError, OSError, cv2.error) as error:
            return self._publish(
                "unavailable", f"已有相机服务未通过检查：{error}；未重启或修改相机会话"
            )
        else:
            return self._publish(
                "reused", "相机服务正常，复用已有服务；退出时不会停止它"
            )
        port = self._local_port()
        if not self.auto_start or port is None:
            return self._publish(
                "unavailable", "相机服务未运行；自动启动已禁用或 URL 不是本机 /raw/base"
            )
        width, height = (
            (self.reference.get("width", 640), self.reference.get("height", 480))
            if self.reference
            else ((640, 360) if self.backend == "kinect2" else (640, 480))
        )
        if any(type(n) is not int or n <= 0 for n in (width, height)):
            return self._publish("unavailable", "会话相机分辨率无效，未启动取流")
        # Verify an IPv4 localhost port is still free (localhost could resolve to IPv6).
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as test:
                test.bind(("127.0.0.1", port))
        except OSError as error:
            return self._publish(
                "unavailable",
                f"相机端口 {port} 已占用或不可用，未启动重复服务：{error}",
            )
        command = self.command(port, width, height)
        try:
            self.log = tempfile.NamedTemporaryFile(
                prefix="rpent-camera-startup-", suffix=".log", delete=False
            )
            self.log_path = Path(self.log.name)
            self.process = subprocess.Popen(
                command,
                stdin=subprocess.DEVNULL,
                stdout=self.log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            deadline = time.monotonic() + self.timeout_s
            last_error = "等待首帧"
            while time.monotonic() < deadline:
                code = self.process.poll()
                if code is not None:
                    raise RuntimeError(
                        f"相机服务退出（code={code}），可能设备不存在或被其他程序占用"
                    )
                try:
                    self.probe(timeout=min(1.0, max(0.05, deadline - time.monotonic())))
                except (
                    urllib.error.URLError,
                    ValueError,
                    KeyError,
                    TypeError,
                    OSError,
                    cv2.error,
                ) as error:
                    last_error = str(error)
                else:
                    if self.process.poll() is not None:
                        raise RuntimeError("取流子进程退出，未接管其他服务")
                    return self._publish(
                        "started",
                        f"已启动原始图像服务 {self.url}，序列号 {self.serial}",
                    )
                time.sleep(0.15)
            raise TimeoutError(f"等待相机首帧超时：{last_error}")
        except (OSError, RuntimeError, ValueError) as error:
            self.close()
            return self._publish(
                "unavailable", f"相机自动启动失败：{error}；日志：{self.log_path}"
            )
        except BaseException:
            self.close()
            raise

    def command(self, port: int, width: int, height: int) -> list[str]:
        """Select the actual device driver; never pass a Kinect serial to RealSense."""
        if self.backend == "kinect2":
            rotation = (self.reference or {}).get("rotate_deg", 0)
            if rotation not in (0, 90, 180, 270):
                raise ValueError("Invalid Kinect rotation")
            return [
                str(KINECT_SERVICE),
                "--serial",
                self.serial,
                "--port",
                str(port),
                "--width",
                str(width),
                "--height",
                str(height),
                "--publish-fps",
                "10",
                "--rotate-deg",
                str(rotation),
            ]
        return [
            sys.executable,
            str(SERVICE),
            "--base-serial",
            self.serial,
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

    def close(self) -> None:
        """Stop only our own child, allowing its pipelines to close on SIGINT."""
        process = self.process
        if process is not None:
            try:
                if process.poll() is None:
                    process.send_signal(signal.SIGINT)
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
                self.process = None
        if self.log is not None:
            self.log.close()
            self.log = None
