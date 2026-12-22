# Copyright 2026 The RPent Authors.
# SPDX-License-Identifier: Apache-2.0
"""Local, nonblocking collision feedback; arm daemons keep their existing protocol."""

from __future__ import annotations

import json
import math
import os
import signal
import socket
import subprocess
import sys
import time
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import Any


@dataclass(frozen=True)
class CollisionConfig:
    """FR3 Duo margin/timeout defaults, with separate local process scheduling."""

    security_margin_m: float = 0.045
    feedback_timeout_s: float = 0.5
    base_separation_m: float = 0.8
    fifo_priority: int = 50
    viewer: bool = True
    excluded_body_pairs: tuple = ()

    def __post_init__(self) -> None:
        if not math.isfinite(self.security_margin_m) or self.security_margin_m < 0:
            raise ValueError("security_margin_m must be finite and nonnegative")
        if not 0 < self.feedback_timeout_s <= 0.5:
            raise ValueError("feedback_timeout_s must be in (0, 0.5]")
        if not 0.3 <= self.base_separation_m <= 1.5:
            raise ValueError("base_separation_m must be in [0.3, 1.5]")
        if self.fifo_priority != 50:
            raise ValueError("collision computation and display require FIFO50")
        if not isinstance(self.viewer, bool):
            raise ValueError("viewer must be a boolean")
        for pair in self.excluded_body_pairs:
            if len(pair) != 2 or not all(isinstance(s, str) for s in pair):
                raise ValueError("excluded_body_pairs must contain pairs of body names")


def cpu_list(text: str) -> set[int]:
    result = set()
    for item in text.strip().split(","):
        if not item:
            continue
        bounds = [int(n) for n in item.split("-")]
        result.update(range(bounds[0], bounds[-1] + 1))
    return result


def select_cpus(control_cpus: list[int], network_cpus: list[int]) -> list[int]:
    """Exclude control/receive CPUs and their SMT siblings without changing them."""
    forbidden = set(control_cpus + network_cpus)
    for cpu in list(forbidden):
        path = Path(f"/sys/devices/system/cpu/cpu{cpu}/topology/thread_siblings_list")
        forbidden.update(cpu_list(path.read_text()))
    available = sorted(os.sched_getaffinity(0) - forbidden)
    if not available:
        raise RuntimeError(
            "no CPU available for FIFO50 collision monitoring outside FCI cores"
        )
    # Keep the monitor off CPU0 when another eligible CPU exists.
    return [available[-1]]


def set_monitor_scheduling(cpus: list[int]) -> None:
    """Apply only to this process; subsequent display threads inherit FIFO50."""
    if not cpus or any(cpu < 0 for cpu in cpus):
        raise ValueError("collision CPU affinity is unavailable")
    # The display child inherits the compute worker's narrow affinity. Its
    # explicitly selected CPU must be allowed to differ from that inherited mask.
    os.sched_setaffinity(0, cpus)
    if os.sched_getaffinity(0) != set(cpus):
        raise ValueError("requested collision CPU affinity was not applied")
    os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(50))


def send_latest(sock: socket.socket, value: dict[str, Any]) -> bool:
    """Drop a sample on backpressure; its age remains visible to the consumer."""
    try:
        sock.send(json.dumps(value, allow_nan=False).encode())
        return True
    except (BlockingIOError, InterruptedError):
        return False


class CollisionResultPublisher:
    """Nonblocking delivery: preserve a violation ahead of the newest result."""

    def __init__(self, sock: socket.socket) -> None:
        self.socket = sock
        self.violation: dict[str, Any] | None = None
        self.latest: dict[str, Any] | None = None

    @property
    def pending(self) -> bool:
        return self.violation is not None or self.latest is not None

    def submit(self, result: dict[str, Any]) -> None:
        self.latest = result
        if result["collision"] and self.violation is None:
            self.violation = result
        self.flush()

    def flush(self) -> None:
        if self.violation is not None:
            if not send_latest(self.socket, self.violation):
                return
            if self.latest is self.violation:
                self.latest = None
            self.violation = None
        if self.latest is not None and send_latest(self.socket, self.latest):
            self.latest = None


class CollisionFeedback:
    """One coordinator owns this endpoint; only fresh measured snapshots are sent."""

    def __init__(self, sock: socket.socket, timeout_s: float = 0.5) -> None:
        self.socket = sock
        self.socket.setblocking(False)
        self.timeout_s = timeout_s
        self.sequence = 0
        self.report: dict[str, Any] | None = None
        self.latched_reason: str | None = None
        self.transport_error: str | None = None

    def observe(self, states: tuple[dict, dict]) -> None:
        self.poll()
        self.sequence += 1
        try:
            send_latest(
                self.socket,
                {
                    "op": "sample",
                    "sequence": self.sequence,
                    "sample_mono_s": min(
                        min(
                            float(s["state_sample_mono_s"]),
                            float(s["gripper_sample_mono_s"]),
                        )
                        for s in states
                    ),
                    "q": [s["q"] for s in states],
                    "width": [s["gripper_width"] for s in states],
                },
            )
        except (OSError, ValueError, KeyError, TypeError, OverflowError) as exc:
            self.transport_error = f"collision transport failed: {exc}"

    def poll(self) -> None:
        try:
            for _ in range(32):
                payload = self.socket.recv(65536)
                message = json.loads(payload)
                if not isinstance(message, dict) or message.get("op") != "result":
                    raise ValueError("invalid collision result")
                seq = message["sequence"]
                if type(seq) is not int or not 0 < seq <= self.sequence:
                    raise ValueError("invalid collision result sequence")
                if self.report is not None and seq <= self.report["sequence"]:
                    continue
                raw_stamp = message["sample_mono_s"]
                if type(raw_stamp) not in (int, float):
                    raise ValueError("invalid collision timestamp type")
                stamp = float(raw_stamp)
                if not math.isfinite(stamp) or not 0 <= stamp <= time.monotonic():
                    raise ValueError("invalid collision timestamp")
                if type(message["collision"]) is not bool:
                    raise ValueError("invalid collision status")
                self.report = message
                if message["collision"]:
                    self.latched_reason = "geometry margin violated: " + str(
                        message.get("pairs", [])
                    )
        except (BlockingIOError, InterruptedError):
            pass
        except (OSError, ValueError, KeyError, TypeError, OverflowError) as exc:
            self.transport_error = f"collision feedback failed: {exc}"

    def reason(self, *, rearm: bool = False) -> str | None:
        self.poll()
        if self.transport_error:
            return self.transport_error
        if self.report is None:
            return "waiting for first measured collision check"
        age = time.monotonic() - self.report["sample_mono_s"]
        if age > self.timeout_s:
            self.latched_reason = (
                f"collision feedback exceeded {self.timeout_s:g}s timeout"
            )
            return self.latched_reason
        if rearm and not self.report["collision"]:
            self.latched_reason = None
        return self.latched_reason

    def close(self) -> None:
        self.socket.close()


class CollisionProcess:
    """Launcher-owned monitor; load models and verify FIFO before starting arms."""

    def __init__(
        self,
        config: dict,
        cpus: list[int],
        log_dir: Path,
        display_cpus: list[int] | None = None,
        *,
        cancelled: Callable[[], bool] | None = None,
    ) -> None:
        if config.get("viewer", True):
            if not display_cpus:
                raise ValueError("viewer requires a separate physical CPU")
            forbidden = set(cpus)
            for cpu in cpus:
                forbidden.update(
                    cpu_list(
                        Path(
                            f"/sys/devices/system/cpu/cpu{cpu}/topology/thread_siblings_list"
                        ).read_text()
                    )
                )
            if forbidden.intersection(display_cpus):
                raise ValueError(
                    "collision computation and viewer cannot share a physical CPU"
                )
        self.socket = None
        self.process = None
        self.log = None
        child = None
        try:
            self.socket, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
            self.log = (log_dir / "collision.log").open("w")
            path = log_dir / "collision.config.json"
            path.write_text(json.dumps(config, indent=2) + "\n")
            script = Path(__file__).resolve().parents[1] / "run_collision_monitor.py"
            if cancelled is not None and cancelled():
                raise InterruptedError("collision startup cancelled")
            self.process = subprocess.Popen(
                [
                    sys.executable,
                    str(script),
                    "--fd",
                    str(child.fileno()),
                    "--config",
                    str(path),
                    "--cpus",
                    ",".join(map(str, cpus)),
                    *(
                        ["--display-cpus", ",".join(map(str, display_cpus))]
                        if display_cpus
                        else []
                    ),
                ],
                pass_fds=(child.fileno(),),
                stdout=self.log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
                env={
                    **os.environ,
                    "OPENBLAS_NUM_THREADS": "1",
                    "OMP_NUM_THREADS": "1",
                    "MKL_NUM_THREADS": "1",
                },
            )
            child.close()
            # Poll process death as well as the socket, rather than hiding startup errors.
            self.socket.settimeout(0.1)
            deadline = time.monotonic() + 60
            while time.monotonic() < deadline:
                if cancelled is not None and cancelled():
                    raise InterruptedError("collision startup cancelled")
                if self.process.poll() is not None:
                    raise RuntimeError(f"collision startup failed; see {self.log.name}")
                try:
                    reply = json.loads(self.socket.recv(65536))
                    break
                except socket.timeout:
                    continue
            else:
                raise TimeoutError("collision model startup exceeded 60 seconds")
            if not isinstance(reply, dict) or reply.get("op") != "ready":
                raise RuntimeError(f"collision startup failed: {reply}")
            self.socket.setblocking(False)
            print(
                f"MuJoCo collision PID={self.process.pid} FIFO50 CPUs={cpus} viewer_CPUs={display_cpus}; "
                f"margin={config['security_margin_m'] * 1000:g} mm; log={self.log.name}",
                flush=True,
            )
        except BaseException:
            if child is not None:
                child.close()
            self.close()
            raise

    def close(self) -> None:
        if self.process is not None:
            # Own the viewer's process group too, including after worker SIGKILL.
            try:
                os.killpg(self.process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                pass
            finally:
                try:
                    os.killpg(self.process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                self.process.wait()
        if self.socket is not None:
            self.socket.close()
        if self.log is not None:
            self.log.close()
