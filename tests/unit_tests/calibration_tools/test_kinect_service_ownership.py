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
"""Exercise compiled startup guards before any camera enumeration or USB access."""

import fcntl
import socket
import subprocess
import uuid
from pathlib import Path

import pytest


@pytest.fixture
def binary():
    path = (
        Path(__file__).resolve().parents[3]
        / "build/calibration_tools/kinect_camera_service"
    )
    if not path.is_file():
        pytest.skip("Optional Kinect executable is not built")
    return path


def test_duplicate_device_is_rejected_before_usb_access(binary):
    serial = "offline-" + uuid.uuid4().hex
    path = Path("/tmp") / f"rpent-kinect-{serial}.lock"
    try:
        with path.open("w") as handle:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
            result = subprocess.run(
                [str(binary), "--serial", serial],
                capture_output=True,
                text=True,
                timeout=3,
            )
        assert result.returncode == 1
        assert "already owned" in result.stderr
        assert "enumerating" not in result.stdout + result.stderr
    finally:
        path.unlink(missing_ok=True)


def test_occupied_port_rejected_before_usb_access_and_releases_lock(binary):
    serial = "offline-" + uuid.uuid4().hex
    path = Path("/tmp") / f"rpent-kinect-{serial}.lock"
    try:
        with socket.socket() as listener:
            listener.bind(("127.0.0.1", 0))
            listener.listen()
            result = subprocess.run(
                [
                    str(binary),
                    "--serial",
                    serial,
                    "--port",
                    str(listener.getsockname()[1]),
                ],
                capture_output=True,
                text=True,
                timeout=3,
            )
        assert result.returncode == 1
        assert "cannot bind" in result.stderr
        assert "enumerating" not in result.stdout + result.stderr
        with path.open("r+") as handle:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
    finally:
        path.unlink(missing_ok=True)
