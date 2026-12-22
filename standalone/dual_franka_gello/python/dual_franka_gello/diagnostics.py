# Copyright 2026 The RPent Authors.
# SPDX-License-Identifier: Apache-2.0
"""Bounded, read-only host observations outside the control processes."""

from __future__ import annotations

import json
import os
import subprocess
import threading
import time
from collections import deque
from pathlib import Path
from typing import Any


def read_text(path: Path) -> str | None:
    """Keep missing/restricted proc fields distinguishable from zero counters."""
    try:
        return path.read_text().strip()
    except OSError:
        return None


def network_routes(addresses: list[str]) -> tuple[list[str], list[dict[str, Any]]]:
    interfaces: set[str] = set()
    routes = []
    for address in addresses:
        try:
            result = subprocess.run(
                ["ip", "-j", "route", "get", address],
                capture_output=True,
                text=True,
                check=True,
                timeout=2,
            )
            entries = json.loads(result.stdout)
            interfaces.update(entry["dev"] for entry in entries if "dev" in entry)
            routes.append({"address": address, "route": entries})
        except (OSError, ValueError, subprocess.SubprocessError) as exc:
            routes.append({"address": address, "error": str(exc)})
    return sorted(interfaces), routes


def thread_sample(task: Path) -> dict[str, Any]:
    result: dict[str, Any] = {"tid": int(task.name)}
    stat = read_text(task / "stat")
    if stat is not None:
        # comm may contain spaces or parentheses; fields start after the final ')'.
        fields = stat[stat.rfind(")") + 2 :].split()
        result.update(
            comm=stat[stat.find("(") + 1 : stat.rfind(")")],
            state=fields[0],
            start_ticks=int(fields[19]),
            cpu=int(fields[36]),
            rt_priority=int(fields[37]),
            policy=int(fields[38]),
        )
    schedstat = read_text(task / "schedstat")
    result["schedstat"] = (
        None if schedstat is None else [int(x) for x in schedstat.split()]
    )
    result["wchan"] = read_text(task / "wchan")
    return result


class HostRecorder:
    """Retain 60 seconds at 4 Hz; perform all serialization after sampling ends."""

    def __init__(
        self, output: Path, interfaces: list[str], routes: list[dict[str, Any]]
    ):
        self.output = output
        self.interfaces = interfaces
        self.samples: deque[dict[str, Any]] = deque(maxlen=240)
        self.children: dict[str, int] = {}
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.thread = threading.Thread(
            target=self._run, name="dfg-host-probe", daemon=True
        )
        self.metadata = {
            "type": "metadata",
            "schema": 1,
            "interval_s": 0.25,
            "capacity": 240,
            "clock": "CLOCK_MONOTONIC",
            "started_mono_s": time.monotonic(),
            "started_wall_time_s": time.time(),
            "kernel": os.uname().release,
            "boot_id": read_text(Path("/proc/sys/kernel/random/boot_id")),
            "sched_schedstats": read_text(Path("/proc/sys/kernel/sched_schedstats")),
            "routes": routes,
            "irq_affinity": self._irq_affinity(),
        }

    def _irq_affinity(self) -> dict[str, Any]:
        result = {}
        for nic in self.interfaces:
            root = Path("/sys/class/net") / nic / "device/msi_irqs"
            result[nic] = {
                irq.name: read_text(
                    Path("/proc/irq") / irq.name / "effective_affinity_list"
                )
                for irq in root.glob("*")
            }
        return result

    def add_process(self, name: str, pid: int) -> None:
        with self.lock:
            self.children[name] = pid

    def start(self) -> None:
        self.baseline = self.sample()
        self.thread.start()

    def sample(self) -> dict[str, Any]:
        result: dict[str, Any] = {"type": "host", "begin_mono_s": time.monotonic()}
        with self.lock:
            children = dict(self.children)
        result["processes"] = {
            name: {
                "pid": pid,
                "threads": [
                    thread_sample(task)
                    for task in Path(f"/proc/{pid}/task").glob("[0-9]*")
                ],
            }
            for name, pid in children.items()
        }
        result["nic_counters"] = {
            nic: {
                key: read_text(Path("/sys/class/net") / nic / "statistics" / key)
                for key in (
                    "rx_packets",
                    "tx_packets",
                    "rx_errors",
                    "tx_errors",
                    "rx_dropped",
                    "tx_dropped",
                    "rx_missed_errors",
                )
            }
            for nic in self.interfaces
        }
        for key, path in {
            "interrupts": "/proc/interrupts",
            "softirqs": "/proc/softirqs",
            "softnet_stat": "/proc/net/softnet_stat",
            "cpu_pressure": "/proc/pressure/cpu",
        }.items():
            result[key] = read_text(Path(path))
        result["end_mono_s"] = time.monotonic()
        return result

    def _run(self) -> None:
        while not self.stop_event.is_set():
            try:
                self.samples.append(self.sample())
            except Exception as exc:
                self.samples.append(
                    {
                        "type": "probe_error",
                        "mono_s": time.monotonic(),
                        "error": str(exc),
                    }
                )
            self.stop_event.wait(0.25)

    def close(self) -> None:
        self.stop_event.set()
        self.thread.join()
        with self.output.open("w") as stream:
            for record in (self.metadata, self.baseline, *self.samples):
                stream.write(json.dumps(record) + "\n")


class KernelRecorder:
    """Own an optional privileged helper; stdin EOF also freezes on parent death."""

    def __init__(self, log_dir: Path, interfaces: list[str]):
        self.log_dir = log_dir
        self.interfaces = interfaces
        self.process: subprocess.Popen | None = None
        self.stream = None
        self.metadata: dict[str, Any] = {}
        self.closed = False

    def start(self) -> None:
        import select
        import sys

        helper = Path(__file__).resolve().parents[1] / "record_fci_kernel.py"
        command = ["sudo", "-n", sys.executable, "-I", str(helper)]
        for nic in self.interfaces:
            command.extend(["--interface", nic])
        self.stream = (self.log_dir / "kernel.trace").open("w")
        self.process = subprocess.Popen(
            command, stdin=subprocess.PIPE, stdout=self.stream, stderr=subprocess.PIPE
        )
        try:
            if not select.select([self.process.stderr], [], [], 10)[0]:
                raise RuntimeError("内核探针启动超时，尚未启动机械臂")
            line = self.process.stderr.readline().decode()
            if not line.startswith("READY "):
                raise RuntimeError("内核探针启动失败：" + line.strip())
            self.metadata = json.loads(line[6:])
            (self.log_dir / "kernel.metadata.json").write_text(
                json.dumps(self.metadata, indent=2)
            )
        except BaseException:
            self.close()
            raise

    def freeze(self) -> None:
        if self.process is not None and self.process.stdin is not None:
            # Nonblocking request; do not wait for trace serialization before arm shutdown.
            try:
                self.process.stdin.close()
            except BrokenPipeError:
                pass
            self.process.stdin = None

    def close(self) -> None:
        if self.closed:
            return
        self.closed = True
        self.freeze()
        if self.process is not None:
            # The helper dumps a bounded ring then removes only its own instance.
            try:
                _, stderr = self.process.communicate(timeout=15)
                self.metadata.update(
                    exit_code=self.process.returncode,
                    stderr=stderr.decode(errors="replace"),
                )
            except subprocess.TimeoutExpired:
                self.metadata["error"] = "kernel trace helper still exporting after 15s"
            if self.metadata.get("error") or self.process.returncode != 0:
                import sys

                print(f"内核探针导出未成功：{self.metadata}", file=sys.stderr)
            (self.log_dir / "kernel.metadata.json").write_text(
                json.dumps(self.metadata, indent=2)
            )
        if self.stream is not None:
            self.stream.close()
