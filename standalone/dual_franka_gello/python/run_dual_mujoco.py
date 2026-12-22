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

"""Teleoperate two upright MuJoCo Pandas from two physical GELLO leaders."""

from __future__ import annotations

import argparse
import json
import logging
import queue
import sys
import threading
import time
from pathlib import Path
from typing import Any

import numpy as np
from dual_franka_gello.console_output import queued_console
from dual_franka_gello.coordinator import (
    CoordinatorConfig,
    DualTeleopCoordinator,
    TeleopMode,
)
from dual_franka_gello.gello import (
    GelloConfig,
    GelloReader,
)
from dual_franka_gello.mujoco_sim import DualPandaMujoco
from dual_franka_gello.operator_controls import handle_control_key
from dual_franka_gello.session_timer import SessionTimer, add_stop_after_argument
from run_dual_teleop import operator_input
from set_gello_usb_latency import ensure_usb_latency

PREALIGNMENT_GUIDANCE_TOLERANCE_RAD = 0.03


def load_json(path: str | Path) -> dict[str, Any]:
    with Path(path).open(encoding="utf-8") as stream:
        value = json.load(stream)
    if not isinstance(value, dict):
        raise ValueError("simulation config root must be an object")
    return value


def format_prealignment(
    side: str,
    leader_q: np.ndarray,
    reference_q: np.ndarray,
    clipped_joints: tuple[int, ...],
    tolerance_rad: float,
) -> tuple[bool, list[str]]:
    """Format RoboLab-style read-only guidance for one GELLO."""
    error = leader_q - reference_q
    adjustment_deg = np.degrees(-error)
    worst = int(np.argmax(np.abs(error)))
    ready = bool(np.max(np.abs(error)) <= tolerance_rad and not clipped_joints)
    state = "NEAR" if ready else "ADJUST"
    lines = [
        f"{side.upper()} {state}: worst J{worst + 1}, "
        f"move {adjustment_deg[worst]:+.1f} deg",
        "  remaining: "
        + ", ".join(
            f"J{index + 1} {value:+.1f}deg"
            for index, value in enumerate(adjustment_deg)
        ),
    ]
    if clipped_joints:
        lines.append(f"  outside Panda limits: {list(clipped_joints)}")
    return ready, lines


def main() -> int:
    with queued_console():
        return _run()


def _run() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True)
    parser.add_argument("--model-root")
    parser.add_argument("--left-port")
    parser.add_argument("--right-port")
    parser.add_argument(
        "--preview-before-enable",
        action="store_true",
        help="let simulated followers track GELLOs during prealignment",
    )
    parser.add_argument("--log-level", default="INFO")
    add_stop_after_argument(parser)
    args = parser.parse_args()
    logging.basicConfig(
        level=getattr(logging, args.log_level.upper()),
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
    )

    config = load_json(args.config)
    if args.left_port:
        config["left"]["gello"]["port"] = args.left_port
    if args.right_port:
        config["right"]["gello"]["port"] = args.right_port
    try:
        ensure_usb_latency(config)
    except (OSError, RuntimeError, ValueError, KeyError, TypeError) as exc:
        print(f"启动失败：{exc}", file=sys.stderr)
        return 1
    simulation_config = config.get("simulation", {})
    initial_q = np.asarray(
        simulation_config.get(
            "initial_q",
            [
                0.0,
                -0.6283185307179586,
                0.0,
                -2.5132741228718345,
                0.0,
                1.8849555921538759,
                0.7853981633974483,
            ],
        ),
        dtype=float,
    )
    simulation = DualPandaMujoco(
        model_root=args.model_root or simulation_config.get("model_root"),
        base_separation_m=float(simulation_config.get("base_separation_m", 0.8)),
        initial_q=initial_q,
    )
    controller_id = config.get("controller_id")
    left_client = simulation.client("left", controller_id=controller_id)
    right_client = simulation.client("right", controller_id=controller_id)

    left_leader: GelloReader | None = None
    right_leader: GelloReader | None = None
    coordinator: DualTeleopCoordinator | None = None
    input_stop = threading.Event()
    input_thread: threading.Thread | None = None
    try:
        left_leader = GelloReader(GelloConfig.from_mapping(config["left"]["gello"]))
        right_leader = GelloReader(GelloConfig.from_mapping(config["right"]["gello"]))
        # RoboLab responsive profiles use a 1 ms Python GIL switch interval.
        sys.setswitchinterval(0.001)
        coordinator = DualTeleopCoordinator(
            left_client,
            right_client,
            left_leader,
            right_leader,
            CoordinatorConfig(**config.get("coordinator", {})),
            home_targets=(initial_q.tolist(), initial_q.tolist()),
        )
        simulation.step()
        coordinator.connect()

        commands: queue.SimpleQueue[str] = queue.SimpleQueue()
        input_thread = threading.Thread(
            target=operator_input, args=(commands, input_stop), daemon=True
        )
        input_thread.start()
        preview_enabled = args.preview_before_enable
        startup_mode = (
            "PREVIEWING mapped GELLO poses"
            if preview_enabled
            else "HOLDING at the fixed initial pose"
        )
        print(
            f"MuJoCo ready; both Pandas are {startup_mode}. "
            "e=home/open, Enter=align/track, p=pause, s=status, q=return and exit",
            flush=True,
        )

        import mujoco.viewer

        control_period = 1.0 / coordinator.config.rate_hz
        next_control = time.monotonic()
        next_guide = next_control
        with mujoco.viewer.launch_passive(simulation.model, simulation.data) as viewer:
            viewer.cam.lookat[:] = [0.0, 0.0, 0.42]
            viewer.cam.distance = 2.25
            viewer.cam.azimuth = 135
            viewer.cam.elevation = -24
            session_timer = SessionTimer(args.stop_after_s)
            while viewer.is_running() and coordinator.mode is not TeleopMode.STOPPED:
                session_timer.pause_if_expired(coordinator)
                started = time.monotonic()
                simulation.step()
                now = time.monotonic()
                if now >= next_control:
                    while not commands.empty():
                        command = commands.get()
                        if preview_enabled and command in {
                            "",
                            "\r",
                            "\n",
                            "enter",
                            "enable",
                        }:
                            coordinator.hold()
                        if handle_control_key(coordinator, command, session_timer):
                            preview_enabled = False
                        elif command in {"status", "s"}:
                            states = coordinator.refresh_states()
                            leaders = coordinator.read_leaders()
                            alignment_q = (
                                left_leader.last_unclipped_target,
                                right_leader.last_unclipped_target,
                            )
                            print(
                                json.dumps(
                                    {
                                        "mode": coordinator.mode.value,
                                        "preview_before_enable": preview_enabled,
                                        "alignment_error_rad": coordinator.alignment_error(
                                            leaders
                                        ),
                                        "left_leader_q": leaders[0][:7].tolist(),
                                        "right_leader_q": leaders[1][:7].tolist(),
                                        "left_unclipped_q": alignment_q[0].tolist(),
                                        "right_unclipped_q": alignment_q[1].tolist(),
                                        "left_q": states[0]["q"],
                                        "right_q": states[1]["q"],
                                        "left_gello_sample_age_s": left_leader.sample_age_s,
                                        "right_gello_sample_age_s": right_leader.sample_age_s,
                                        "left_clipped_joints": left_leader.last_clipped_joints,
                                        "right_clipped_joints": right_leader.last_clipped_joints,
                                    }
                                ),
                                flush=True,
                            )
                    if coordinator.returning_home:
                        preview_enabled = False
                        if coordinator.home_once():
                            print(
                                "HOME REACHED; both Hands open. Enter=align/track; q=return and exit.",
                                flush=True,
                            )
                    elif coordinator.mode is TeleopMode.ALIGNING:
                        if coordinator.alignment_once():
                            print(
                                "ACTIVE: both GELLOs aligned; paired control started",
                                flush=True,
                            )
                        elif now >= next_guide:
                            print(
                                "WAITING FOR ALIGNMENT "
                                + json.dumps(coordinator.alignment),
                                flush=True,
                            )
                            next_guide = now + 1.0
                    elif coordinator.mode is TeleopMode.ACTIVE:
                        coordinator.command_once()
                    elif coordinator.mode is TeleopMode.HOLDING:
                        if not preview_enabled:
                            coordinator.hold()
                        try:
                            leaders = coordinator.read_leaders()
                        except RuntimeError as exc:
                            coordinator.refresh_states()
                            if now >= next_guide:
                                follower_state = (
                                    "Pandas frozen at last valid preview pose."
                                    if preview_enabled
                                    else "Pandas remain fixed."
                                )
                                print(
                                    "\033[2J\033[H"
                                    "PREALIGNMENT: waiting for fresh GELLO samples; "
                                    f"{follower_state}\n{exc}\nq: quit",
                                    flush=True,
                                )
                                next_guide = now + 0.5
                            next_control = now + control_period
                            continue
                        if preview_enabled:
                            simulation.preview(
                                leaders[0][:7],
                                leaders[1][:7],
                                0.08 * (1.0 - float(np.clip(leaders[0][7], 0.0, 1.0))),
                                0.08 * (1.0 - float(np.clip(leaders[1][7], 0.0, 1.0))),
                            )
                        if now >= next_guide:
                            alignment_q = (
                                left_leader.last_unclipped_target,
                                right_leader.last_unclipped_target,
                            )
                            left_ready, left_lines = format_prealignment(
                                "left",
                                alignment_q[0],
                                initial_q,
                                left_leader.last_clipped_joints,
                                PREALIGNMENT_GUIDANCE_TOLERANCE_RAD,
                            )
                            right_ready, right_lines = format_prealignment(
                                "right",
                                alignment_q[1],
                                initial_q,
                                right_leader.last_clipped_joints,
                                PREALIGNMENT_GUIDANCE_TOLERANCE_RAD,
                            )
                            heading = (
                                "ALIGNMENT GUIDANCE: both GELLOs are near the initial pose."
                                if left_ready and right_ready
                                else (
                                    "ALIGNMENT GUIDANCE: Pandas follow mapped GELLO poses."
                                    if preview_enabled
                                    else "ALIGNMENT GUIDANCE: Pandas remain fixed."
                                )
                            )
                            print(
                                "\033[2J\033[H"
                                + "\n".join(
                                    [heading, *left_lines, *right_lines, "q: quit"]
                                ),
                                flush=True,
                            )
                            next_guide = now + 0.5
                    next_control = now + control_period
                viewer.sync()
                remaining = float(simulation.model.opt.timestep) - (
                    time.monotonic() - started
                )
                if remaining > 0:
                    time.sleep(remaining)
        return 0
    except KeyboardInterrupt:
        return 130
    finally:
        if coordinator is not None:
            input_stop.set()
            if input_thread is not None:
                input_thread.join(timeout=0.5)
            coordinator.close()
        else:
            if right_leader is not None:
                right_leader.close()
            if left_leader is not None:
                left_leader.close()


if __name__ == "__main__":
    sys.exit(main())
