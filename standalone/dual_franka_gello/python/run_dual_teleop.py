#!/usr/bin/env python3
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

"""Run standalone dual-GELLO teleoperation without ROS or RPent."""

from __future__ import annotations

import argparse
import json
import logging
import os
import queue
import select
import socket
import sys
import termios
import threading
import time
import tty
from pathlib import Path
from typing import Any

from dual_franka_gello.client import ArmClient
from dual_franka_gello.collision import CollisionFeedback
from dual_franka_gello.console_output import queued_console
from dual_franka_gello.coordinator import (
    CoordinatorConfig,
    DualTeleopCoordinator,
    TeleopMode,
)
from dual_franka_gello.gello import GelloConfig, GelloReader
from dual_franka_gello.home import home_joints
from dual_franka_gello.operator_controls import handle_control_key
from dual_franka_gello.session_timer import SessionTimer, add_stop_after_argument


def load_json(path: str | Path) -> dict[str, Any]:
    with Path(path).open(encoding="utf-8") as stream:
        value = json.load(stream)
    if not isinstance(value, dict):
        raise ValueError("teleop config root must be an object")
    return value


def wait_ready(
    client: ArmClient,
    timeout_s: float,
    *,
    state_max_age_s: float,
    gripper_max_age_s: float,
) -> dict[str, Any]:
    deadline = time.monotonic() + timeout_s
    last: dict[str, Any] | None = None
    while time.monotonic() < deadline:
        last = client.state()
        if (
            last.get("ready")
            and not last.get("stopping")
            and int(last.get("fault_code", 0)) == 0
            and int(last.get("state_sequence", 0)) > 0
            and float(last.get("state_age_s", 1e9)) < state_max_age_s
            and float(last.get("gripper_age_s", 1e9)) < gripper_max_age_s
        ):
            return last
        time.sleep(0.1)
    raise RuntimeError(f"daemon did not become ready: {last}")


def operator_input(commands: queue.SimpleQueue[str], stop: threading.Event) -> None:
    """Read letter keys and Enter without waiting for a complete input line."""
    fd = sys.stdin.fileno()
    if not os.isatty(fd):
        while not stop.is_set():
            try:
                command = input().strip().lower()
            except EOFError:
                commands.put("q")
                return
            if command in {"s", "e", "p", "h", "q", "", "\r", "\n"}:
                commands.put(command)
        return

    original = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        while not stop.is_set():
            readable, _, _ = select.select([fd], [], [], 0.1)
            if not readable:
                continue
            data = os.read(fd, 1)
            if not data:
                commands.put("q")
                return
            command = data.decode(errors="ignore").lower()
            if command in {"s", "e", "p", "h", "q", "", "\r", "\n"}:
                commands.put(command)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, original)


def main() -> int:
    with queued_console():
        return _run()


def _run() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True)
    parser.add_argument("--log-level", default="INFO")
    parser.add_argument("--collision-fd", type=int, help=argparse.SUPPRESS)
    parser.add_argument(
        "--collision-timeout-s", type=float, default=0.5, help=argparse.SUPPRESS
    )
    add_stop_after_argument(parser)
    args = parser.parse_args()
    logging.basicConfig(
        level=getattr(logging, args.log_level.upper()),
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
    )
    config_path = Path(args.config).resolve()
    config = load_json(config_path)
    coordinator_config = CoordinatorConfig(**config.get("coordinator", {}))
    home_targets = tuple(
        home_joints(config[side]["arm_home"]).tolist() for side in ("left", "right")
    )
    controller_id = config.get("controller_id")
    left_client = ArmClient(
        config["left"]["socket"],
        controller_id=controller_id,
        timeout_s=float(config.get("socket_timeout_s", 0.2)),
    )
    right_client = ArmClient(
        config["right"]["socket"],
        controller_id=controller_id,
        timeout_s=float(config.get("socket_timeout_s", 0.2)),
    )
    startup_timeout_s = float(config.get("startup_timeout_s", 10.0))
    wait_ready(
        left_client,
        startup_timeout_s,
        state_max_age_s=coordinator_config.state_max_age_s,
        gripper_max_age_s=coordinator_config.gripper_max_age_s,
    )
    wait_ready(
        right_client,
        startup_timeout_s,
        state_max_age_s=coordinator_config.state_max_age_s,
        gripper_max_age_s=coordinator_config.gripper_max_age_s,
    )

    left_leader: GelloReader | None = None
    right_leader: GelloReader | None = None
    coordinator: DualTeleopCoordinator | None = None
    try:
        left_leader = GelloReader(
            GelloConfig.from_mapping(config["left"]["gello"]),
        )
        right_leader = GelloReader(
            GelloConfig.from_mapping(config["right"]["gello"]),
        )
        # RoboLab responsive profiles use a 1 ms Python GIL switch interval.
        sys.setswitchinterval(0.001)
        coordinator = DualTeleopCoordinator(
            left_client,
            right_client,
            left_leader,
            right_leader,
            coordinator_config,
            home_targets=home_targets,
            collision=(
                CollisionFeedback(
                    socket.socket(fileno=args.collision_fd), args.collision_timeout_s
                )
                if args.collision_fd is not None
                else None
            ),
        )
        commands: queue.SimpleQueue[str] = queue.SimpleQueue()
        input_stop = threading.Event()
        input_thread = threading.Thread(
            target=operator_input, args=(commands, input_stop), daemon=True
        )
        input_thread.start()
        coordinator.connect()
        # Complete the first measured check before arming the session timer.
        # Remain in existing HOLD if the worker never replies; the main loop
        # exposes the fault and keeps operator controls available.
        if coordinator.collision is not None:
            check_deadline = time.monotonic() + coordinator.collision.timeout_s
            while (
                coordinator.collision.report is None
                and coordinator.collision.transport_error is None
                and time.monotonic() < check_deadline
            ):
                coordinator.hold()
                time.sleep(1.0 / coordinator.config.rate_hz)
        print(
            "INIT HOLD. Clear both home paths, then press e=startup home. "
            "Enter=track after <30 deg alignment, p=pause, s=status, q=return home and exit",
            flush=True,
        )
        period = 1.0 / coordinator.config.rate_hz
        deadline = time.monotonic()
        next_gello_warning = deadline
        session_timer = SessionTimer(args.stop_after_s)
        while coordinator.mode is not TeleopMode.STOPPED:
            if not coordinator.check_collision():
                session_timer.suspend()
            session_timer.pause_if_expired(coordinator)
            while not commands.empty():
                command = commands.get()
                if handle_control_key(coordinator, command, session_timer):
                    continue
                if command in {"status", "s"}:
                    states = coordinator.refresh_states()
                    try:
                        leaders = coordinator.read_leaders()
                    except RuntimeError as exc:
                        print(
                            json.dumps(
                                {
                                    "mode": coordinator.mode.value,
                                    "collision_pause_reason": coordinator.collision_pause_reason,
                                    "collision_report": coordinator.collision.report
                                    if coordinator.collision
                                    else None,
                                    "takeover_alignment": coordinator.alignment,
                                    "gello_error": str(exc),
                                    "left_fault": states[0]["fault"],
                                    "right_fault": states[1]["fault"],
                                    "left_gello_sample_age_s": left_leader.sample_age_s,
                                    "right_gello_sample_age_s": right_leader.sample_age_s,
                                    "left_clipped_joints": left_leader.last_clipped_joints,
                                    "right_clipped_joints": right_leader.last_clipped_joints,
                                }
                            ),
                            flush=True,
                        )
                        continue
                    print(
                        json.dumps(
                            {
                                "mode": coordinator.mode.value,
                                "collision_pause_reason": coordinator.collision_pause_reason,
                                "collision_report": coordinator.collision.report
                                if coordinator.collision
                                else None,
                                "takeover_alignment": coordinator.alignment,
                                "alignment_error_rad": coordinator.alignment_error(
                                    leaders
                                ),
                                "left_fault": states[0]["fault"],
                                "right_fault": states[1]["fault"],
                                "left_gello_sample_age_s": left_leader.sample_age_s,
                                "right_gello_sample_age_s": right_leader.sample_age_s,
                                "left_clipped_joints": left_leader.last_clipped_joints,
                                "right_clipped_joints": right_leader.last_clipped_joints,
                            }
                        ),
                        flush=True,
                    )
            if coordinator.mode is TeleopMode.STOPPED:
                break
            if coordinator.returning_home:
                if coordinator.home_once():
                    print(
                        "HOME REACHED; both Hands open. "
                        + (
                            "Session finished."
                            if coordinator.mode is TeleopMode.STOPPED
                            else "Press Enter to wait for <30 deg alignment and track."
                        ),
                        flush=True,
                    )
            elif coordinator.mode is TeleopMode.ALIGNING:
                if coordinator.alignment_once():
                    print(
                        "ACTIVE: both GELLOs aligned; paired control started",
                        flush=True,
                    )
                elif time.monotonic() >= next_gello_warning:
                    print(
                        "WAITING FOR ALIGNMENT " + json.dumps(coordinator.alignment),
                        flush=True,
                    )
                    next_gello_warning = time.monotonic() + 1.0
            elif coordinator.mode is TeleopMode.ACTIVE:
                coordinator.command_once()
            else:
                try:
                    coordinator.read_leaders()
                except RuntimeError as exc:
                    now = time.monotonic()
                    if now >= next_gello_warning:
                        print(
                            f"HOLDING: waiting for fresh GELLO samples: {exc}",
                            flush=True,
                        )
                        next_gello_warning = now + 0.5
                coordinator.hold()
            deadline += period
            now = time.monotonic()
            if deadline < now:
                deadline = now
            time.sleep(max(0.0, deadline - time.monotonic()))
        return 0
    except KeyboardInterrupt:
        return 130
    finally:
        if coordinator is not None:
            input_stop.set()
            input_thread.join(timeout=0.5)
        if coordinator is not None:
            coordinator.close()
        else:
            if right_leader is not None:
                right_leader.close()
            if left_leader is not None:
                left_leader.close()


if __name__ == "__main__":
    sys.exit(main())
