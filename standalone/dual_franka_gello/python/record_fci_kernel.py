#!/usr/bin/env python3
# Copyright 2026 The RPent Authors.
# SPDX-License-Identifier: Apache-2.0
"""Record a private ftrace instance until stdin closes or receives a line.

Invoked by start_dual_teleop with sudo only on --trace-kernel. Output goes to
inherited file descriptors opened by the unprivileged launcher. Never touches
the global tracer, scheduling policy, IRQ affinity, network or robot settings.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import select
import shutil
import signal
import sys
import time
import uuid
from pathlib import Path


class TraceInstance:
    def __init__(self, root: Path, interfaces: list[str]):
        self.path = root / "instances" / ("dfg-" + uuid.uuid4().hex)
        self.interfaces = interfaces
        self.events: list[str] = []
        self.unavailable: list[str] = []
        self.created = False

    def write(self, name: str, value: str) -> None:
        (self.path / name).write_text(value)

    def event(
        self, name: str, event_filter: str | None = None, *, required: bool = False
    ) -> None:
        directory = self.path / "events" / name
        if not (directory / "enable").exists():
            if required:
                raise RuntimeError(f"required tracepoint unavailable: {name}")
            self.unavailable.append(name)
            return
        if event_filter:
            # A rejected filter must not silently turn into system-wide packet capture.
            (directory / "filter").write_text(event_filter)
        (directory / "enable").write_text("1")
        self.events.append(name)

    def start(self) -> dict:
        self.path.mkdir()
        self.created = True
        self.write("tracing_on", "0")
        self.write("current_tracer", "nop")
        self.write("trace_clock", "mono")
        self.write(
            "buffer_size_kb", "2048"
        )  # Per CPU, overwrite ring, no live disk writes.
        self.write("options/overwrite", "1")
        self.event("sched/sched_switch", required=True)
        self.event("sched/sched_wakeup", 'comm == "dfg-control"', required=True)
        irqs = sorted(
            {
                int(p.name)
                for nic in self.interfaces
                for p in (Path("/sys/class/net") / nic / "device/msi_irqs").glob(
                    "[0-9]*"
                )
            }
        )
        if irqs:
            irq_filter = " || ".join(f"irq == {irq}" for irq in irqs)
            for event in ("irq_handler_entry", "irq_handler_exit"):
                self.event("irq/" + event, irq_filter)
        else:
            self.unavailable.append("NIC MSI IRQ discovery")
        for event in ("softirq_raise", "softirq_entry", "softirq_exit"):
            self.event("irq/" + event, "vec == 2 || vec == 3")
        net_filter = " || ".join(f'name == "{nic}"' for nic in self.interfaces)
        if net_filter:
            for event in ("net_dev_queue", "net_dev_xmit", "netif_receive_skb"):
                self.event("net/" + event, net_filter)
        self.write("tracing_on", "1")
        return {
            "instance": self.path.name,
            "clock": "mono",
            "mono_s": time.monotonic(),
            "buffer_kb_per_cpu": 2048,
            "events": self.events,
            "unavailable": self.unavailable,
            "interfaces": self.interfaces,
            "irqs": irqs,
        }

    def freeze(self) -> None:
        self.write("tracing_on", "0")

    def dump(self, stream) -> None:
        stream.write("# frozen_mono_s=" + str(time.monotonic()) + "\n")
        for path in sorted((self.path / "per_cpu").glob("cpu*/stats")):
            stream.write(
                "# "
                + str(path.relative_to(self.path))
                + " "
                + path.read_text().strip().replace("\n", "; ")
                + "\n"
            )
        with (self.path / "trace").open() as source:
            shutil.copyfileobj(source, stream)
        stream.flush()

    def close(self) -> None:
        if self.created:
            self.freeze()
            self.write("events/enable", "0")
            # tracefs removes its virtual children with the instance directory.
            self.path.rmdir()
            self.created = False


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--interface", action="append", default=[])
    args = parser.parse_args()
    if not args.interface or any(
        not re.fullmatch(r"[A-Za-z0-9_.:-]+", nic) for nic in args.interface
    ):
        parser.error("at least one valid --interface is required")
    root = Path("/sys/kernel/tracing")
    trace = TraceInstance(root, args.interface)
    interrupted = False

    def stop(signum, frame):
        nonlocal interrupted
        interrupted = True

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop)
    try:
        metadata = trace.start()
        print("READY " + json.dumps(metadata), file=sys.stderr, flush=True)
        while not interrupted:
            if select.select([sys.stdin], [], [], 0.2)[0]:
                os.read(sys.stdin.fileno(), 4096)  # Data or EOF: freeze immediately.
                break
        trace.freeze()
        trace.dump(sys.stdout)
        return 0
    except Exception as exc:
        print(f"kernel trace failed: {exc}", file=sys.stderr, flush=True)
        return 1
    finally:
        trace.close()


if __name__ == "__main__":
    sys.exit(main())
