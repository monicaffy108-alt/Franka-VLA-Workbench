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
"""Exclusive, monitored Robotiq closure using the existing SDK diagnostic tool."""

from __future__ import annotations

import json
import logging
import os
import select
import subprocess
import sys
import threading
import time
from pathlib import Path

LOGGER = logging.getLogger(__name__)
ROOT = Path(__file__).resolve().parents[1]
DEFAULT_TOOL = ROOT / "build/pi05_control/pi05_gripper_tool"
DEFAULT_PROFILE = ROOT / "pi05_control/config/bridge.robot60.json"


def load_settings(path: Path) -> dict:
    """Use the existing robot profile's calibrated endpoint and operating limits."""
    data = json.loads(path.read_text())
    if data.get("gripper_type") != "robotiq_2f85":
        raise ValueError("Calibration hold requires the Robotiq 2F-85 profile")
    result = {
        "device": data["gripper_device"],
        "position": data["robotiq_closed_position"],
        "speed": data["gripper_speed"],
        "force": data["gripper_force"],
    }
    if not isinstance(result["device"], str) or not result["device"]:
        raise ValueError("A concrete gripper serial device is required")
    for key in ("position", "speed", "force"):
        if type(result[key]) is not int or not 1 <= result[key] <= 255:
            raise ValueError(f"Invalid gripper register {key}")
    return result


def ready(status: dict) -> None:
    """Refuse inactive/faulted devices; never activate, reset or recover implicitly."""
    if (
        not status.get("activated")
        or status.get("status") != 3
        or status.get("fault") != 0
    ):
        raise ValueError(
            "Gripper is not activated/ready or has a fault; no automatic activation/recovery "
            f"(gACT={status.get('activated')}, gSTA={status.get('status')}, "
            f"gFLT={status.get('fault')}, gPO={status.get('position')})"
        )


def closed(status: dict, target: int) -> bool:
    """Require the requested endpoint, stationary arrival and no object stop."""
    ready(status)
    return (
        status.get("goto_requested") is True
        and status.get("requested_position") == target
        and status.get("object_detection") == 3
        and type(status.get("position")) is int
        and abs(status["position"] - target) <= 1
    )


class ToolConnection:
    """Bounded JSON-line requests to the single serial-owning SDK subprocess."""

    def __init__(self, tool: Path, device: str, log: Path) -> None:
        self.log = log.open("ab")
        self.buffer = b""
        try:
            self.process = subprocess.Popen(
                [str(tool), "--device", device],
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=self.log,
                start_new_session=True,
                bufsize=0,
            )
        except BaseException:
            self.log.close()
            raise

    def request(self, request: dict) -> dict:
        """Return one bounded response; partial lines cannot block indefinitely."""
        self.process.stdin.write((json.dumps(request) + "\n").encode())
        self.process.stdin.flush()
        deadline = time.monotonic() + 0.5
        while b"\n" not in self.buffer:
            remaining = deadline - time.monotonic()
            if (
                remaining <= 0
                or not select.select([self.process.stdout], [], [], remaining)[0]
            ):
                raise TimeoutError("Gripper helper feedback timed out")
            chunk = os.read(self.process.stdout.fileno(), 4096)
            if not chunk:
                raise ValueError(
                    "Gripper helper exited; inspect gripper_hold.log (device may be occupied)"
                )
            self.buffer += chunk
            if len(self.buffer) > 8192:
                raise ValueError("Oversized gripper helper response")
        line, self.buffer = self.buffer.split(b"\n", 1)
        response = json.loads(line)
        if "error" in response:
            raise ValueError(f"Gripper helper: {response['error']}")
        return response

    def close(self) -> None:
        """Close input so the helper stops motion, then bound process cleanup."""
        self.process.stdin.close()
        try:
            self.process.wait(timeout=1)
        except subprocess.TimeoutExpired:
            self.process.terminate()
            try:
                self.process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=1)
        finally:
            self.process.stdout.close()
            self.log.close()


class GripperHold:
    """Close once, maintain ownership/feedback while collecting, stop on failure."""

    def __init__(self, tool: Path, settings: dict, root: Path) -> None:
        self.tool, self.settings, self.root = tool, settings, root
        self._stop = threading.Event()
        self._startup = threading.Event()
        self._lock = threading.Lock()
        self._feedback = None
        self._error = None
        self._thread = None
        self.motion_command_attempted = False
        self.stop_confirmed = False
        self.cleanup_error = None

    def __enter__(self):
        LOGGER.warning(
            "Closing Robotiq to register %s (speed=%s, force=%s); keep fingers clear",
            self.settings["position"],
            self.settings["speed"],
            self.settings["force"],
        )
        self._thread = threading.Thread(
            target=self._run, name="calibration-gripper-hold", daemon=True
        )
        self._thread.start()
        try:
            if not self._startup.wait(12):
                raise TimeoutError("Timed out waiting for gripper closure")
            self.check()
        except BaseException:
            self._stop.set()
            self._thread.join(timeout=4)
            raise
        LOGGER.info(
            "Gripper closure verified; monitoring throughout manual touch acquisition"
        )
        return self

    def _fail(self, error: Exception) -> None:
        with self._lock:
            if self._error is None:
                self._error = str(error)
        self._startup.set()
        LOGGER.error("Gripper hold stopped: %s", error)

    def _run(self) -> None:
        connection = None
        commanded = False
        try:
            connection = ToolConnection(
                self.tool, self.settings["device"], self.root / "gripper_hold.log"
            )
            status = connection.request({"op": "status"})
            # An idle serial device may report the SDK's NoCommunication (0x09).
            # Give read-only polling time to restore communications; never clear
            # faults with reset/activation/motion commands.
            reconnect_deadline = time.monotonic() + 2
            while (
                status.get("activated") is True
                and status.get("status") == 3
                and status.get("fault") == 9
                and time.monotonic() < reconnect_deadline
            ):
                if self._stop.wait(0.05):
                    return
                status = connection.request({"op": "status"})
            ready(status)
            if self._stop.is_set():
                return
            commanded = True  # An acknowledgement failure still requires stop.
            self.motion_command_attempted = True
            status = connection.request(
                {
                    "op": "move",
                    **{k: self.settings[k] for k in ("position", "speed", "force")},
                }
            )
            deadline = time.monotonic() + 10
            stable = 0
            established = False
            while not self._stop.is_set():
                is_closed = closed(status, self.settings["position"])
                if status.get("object_detection") in (1, 2):
                    raise ValueError(
                        "Gripper stopped on an object; fully closed geometry is not established"
                    )
                if established and not is_closed:
                    raise ValueError(
                        "Gripper left the closed endpoint; no automatic reclose"
                    )
                stable = stable + 1 if is_closed else 0
                if stable >= 3:
                    established = True
                    with self._lock:
                        self._feedback = {
                            **status,
                            "host_monotonic_s": time.monotonic(),
                            "host_time_s": time.time(),
                            "target_position": self.settings["position"],
                        }
                    self._startup.set()
                if not established and time.monotonic() > deadline:
                    raise TimeoutError("Gripper did not reach its closed endpoint")
                if self._stop.wait(0.05):
                    break
                # Keep the helper's 250 ms watchdog fed. Do not repeat motion commands.
                status = connection.request({"op": "status"})
        except Exception as error:
            self._fail(error)
        finally:
            if connection is not None:
                if commanded:
                    try:
                        response = connection.request({"op": "stop"})
                        if response.get("goto_requested") is not False:
                            raise ValueError("Gripper STOP was not confirmed")
                        self.stop_confirmed = True
                    except Exception as error:
                        self.cleanup_error = str(error)
                        self._fail(error)
                try:
                    connection.close()
                except Exception as error:
                    self.cleanup_error = str(error)
                    self._fail(error)

    def check(self) -> dict:
        """Reject capture after any fault, stale status or loss of closed position."""
        with self._lock:
            error, status = self._error, self._feedback
        if error:
            raise ValueError(
                f"Gripper hold failed: {error}; exit and resolve before restarting"
            )
        if status is None or time.monotonic() - status["host_monotonic_s"] > 0.25:
            raise ValueError("No fresh verified closed-gripper feedback")
        if not closed(status, self.settings["position"]):
            raise ValueError("Gripper is not fully closed")
        return dict(status)

    def prompt(self, message: str) -> str:
        """Wait for operator input while allowing closure failures to abort promptly."""
        print(message, end="", flush=True)
        while True:
            self.check()
            if select.select([sys.stdin], [], [], 0.1)[0]:
                answer = sys.stdin.readline()
                if not answer:
                    raise EOFError
                self.check()
                return answer.rstrip("\n")

    def stop_outcome(self) -> str:
        """Report cleanup evidence without conflating readiness faults with STOP failure."""
        if self._thread is not None and self._thread.is_alive():
            return "unconfirmed"
        if self.cleanup_error:
            return "unconfirmed"
        if not self.motion_command_attempted:
            return "not_commanded"
        return "confirmed" if self.stop_confirmed else "unconfirmed"

    def request_stop(self) -> None:
        """Request cooperative STOP without blocking the UI or waiting for arm reads."""
        self._stop.set()

    def __exit__(self, exc_type, exc, traceback):
        self._stop.set()
        self._thread.join(timeout=4)
        if self._thread.is_alive():
            raise RuntimeError("Gripper monitor failed to stop within timeout")
        if self._error and exc_type is None:
            raise ValueError(f"Gripper hold failed: {self._error}")
        LOGGER.info("Gripper monitoring stopped; no open command was sent")
