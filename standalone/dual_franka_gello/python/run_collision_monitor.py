#!/usr/bin/env python3
# Copyright 2026 The RPent Authors.
# SPDX-License-Identifier: Apache-2.0
"""FIFO50 measured-pose collision worker and separate, optional MuJoCo viewer."""

from __future__ import annotations

import argparse
import json
import math
import os
import select
import signal
import socket
import subprocess
import sys
import time
import traceback
from pathlib import Path

from dual_franka_gello.collision import (
    CollisionConfig,
    CollisionResultPublisher,
    send_latest,
    set_monitor_scheduling,
)
from dual_franka_gello.console_output import AsyncConsole, queued_console


def latest_sample(sock: socket.socket) -> dict | None:
    """Bound drain work so FIFO threads yield even if a sender misbehaves."""
    last = None
    for _ in range(32):
        try:
            sample = json.loads(sock.recv(65536))
        except BlockingIOError:
            break
        if not isinstance(sample, dict) or sample.get("op") != "sample":
            raise ValueError("expected measured sample")
        if type(sample.get("sequence")) is not int or sample["sequence"] <= 0:
            raise ValueError("invalid sample sequence")
        stamp = sample.get("sample_mono_s")
        if type(stamp) not in (int, float) or not math.isfinite(stamp) or stamp < 0:
            raise ValueError("invalid sample timestamp")
        last = sample
    # Never evaluate the middle of a backlog just because a work budget expired.
    # The next iteration drains another bounded batch, then checks its tail.
    if select.select([sock], [], [], 0)[0]:
        return None
    return last


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fd", type=int, required=True)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--cpus", required=True)
    parser.add_argument("--display-only", action="store_true")
    parser.add_argument("--display-cpus")
    args = parser.parse_args()
    config = CollisionConfig(**json.loads(args.config.read_text()))
    sock = socket.socket(fileno=args.fd)
    sock.setblocking(False)
    # Set affinity before importing native libraries. All subsequently created
    # compute/display threads inherit this process's placement and FIFO policy.
    set_monitor_scheduling([int(c) for c in args.cpus.split(",")])
    try:
        with queued_console() as output:
            try:
                return run_monitor(args, config, sock, output)
            except Exception:
                # Keep the error traceback on the same bounded writer. Restoring
                # stderr before reporting would block again on a failed log sink.
                traceback.print_exc()
                return 1
    finally:
        sock.close()


def run_monitor(
    args, config: CollisionConfig, sock: socket.socket, output: AsyncConsole
) -> int:
    from dual_franka_gello.collision_geometry import CollisionGeometry

    geometry = CollisionGeometry(config)
    running = True

    def stop(signum, frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    display = None
    display_sock = None
    viewer = None
    try:
        if args.display_only:
            import mujoco.viewer

            viewer = mujoco.viewer.launch_passive(geometry.model, geometry.data)
            # Verify the renderer's native thread as well as the Python thread.
            for task in Path("/proc/self/task").iterdir():
                tid = int(task.name)
                if tid == output.writer_tid:
                    continue
                try:
                    os.sched_setaffinity(tid, [int(c) for c in args.cpus.split(",")])
                    os.sched_setscheduler(tid, os.SCHED_FIFO, os.sched_param(50))
                except ProcessLookupError:
                    pass  # Native libraries can retire short-lived helper threads.
        elif config.viewer:
            if not args.display_cpus:
                raise ValueError("viewer requires a separate CPU assignment")
            display_sock, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
            try:
                display = subprocess.Popen(
                    [
                        sys.executable,
                        str(Path(__file__).resolve()),
                        "--fd",
                        str(child.fileno()),
                        "--config",
                        str(args.config),
                        "--cpus",
                        args.display_cpus,
                        "--display-only",
                    ],
                    pass_fds=(child.fileno(),),
                )
            finally:
                child.close()
            display_sock.settimeout(0.1)
            deadline = time.monotonic() + 30
            while running and time.monotonic() < deadline:
                if display.poll() is not None:
                    raise RuntimeError(
                        "MuJoCo viewer failed; use --collision-headless for no display"
                    )
                try:
                    ready = json.loads(display_sock.recv(65536))
                    if ready.get("op") != "ready":
                        raise RuntimeError("invalid viewer startup")
                    break
                except socket.timeout:
                    continue
            else:
                raise RuntimeError("MuJoCo viewer did not become ready")
            display_sock.setblocking(False)
        send_latest(
            sock,
            {
                "op": "ready",
                "fifo": 50,
                "pid": os.getpid(),
                "pairs": len(geometry.pairs),
                "log_writer_tid": output.writer_tid,
            },
        )
        print(
            json.dumps(
                {
                    "event": "ready",
                    "pid": os.getpid(),
                    "display": args.display_only,
                    "log_writer_tid": output.writer_tid,
                    "fifo": os.sched_getparam(0).sched_priority,
                    "cpus": sorted(os.sched_getaffinity(0)),
                    "config": vars(config),
                }
            ),
            flush=True,
        )
        next_render = 0.0
        publisher = CollisionResultPublisher(sock)
        last_sequence = 0
        while running:
            if viewer is not None and not viewer.is_running():
                break
            if not args.display_only:
                publisher.flush()
            # Retry pending results even when no additional samples arrive.
            if not select.select([sock], [], [], 0.01 if publisher.pending else 0.05)[
                0
            ]:
                continue
            sample = latest_sample(sock)
            if sample is None or sample["sequence"] <= last_sequence:
                time.sleep(0.0001)
                continue
            last_sequence = sample["sequence"]
            age = time.monotonic() - float(sample["sample_mono_s"])
            if not 0 <= age <= config.feedback_timeout_s:
                # Never renew feedback from an old snapshot.
                continue
            if args.display_only:
                with viewer.lock():
                    geometry.apply(sample)
                viewer.sync()
                time.sleep(1 / 30)
                continue
            result = geometry.check(sample)
            publisher.submit(result)
            print(json.dumps(result), flush=True)
            if display_sock is not None and time.monotonic() >= next_render:
                try:
                    send_latest(display_sock, sample)
                except OSError:
                    display_sock.close()
                    display_sock = None
                    print(
                        "Viewer closed; collision computation remains active.",
                        flush=True,
                    )
                next_render = time.monotonic() + 1 / 30
            # Event-driven like FR3 Duo, with a cooperative yield under FIFO.
            time.sleep(0.0001)
    finally:
        if viewer is not None:
            viewer.close()
        if display is not None and display.poll() is None:
            display.terminate()
            try:
                display.wait(timeout=2)
            except subprocess.TimeoutExpired:
                display.kill()
                display.wait()
        if display_sock is not None:
            display_sock.close()
        sock.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
