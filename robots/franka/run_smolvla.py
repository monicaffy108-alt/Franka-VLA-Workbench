# Copyright 2026 The RPent Authors. Apache-2.0.
"""Run a wrist-only SmolVLA policy through the existing native RoboLab Env."""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
from typing import Any, TextIO

import numpy as np
from scipy.spatial.transform import Rotation

from robots.franka.env_client import FrankaEnvClient
from robots.franka.vr_cameras import resize_with_pad
from rpent.robots.components.vla_client_base import BaseVLAClient
from rpent.utils.config import get_repo_root
from rpent.utils.daemon import ProcessDaemon, pick_free_port
from rpent.utils.rpc import wait_for_ready
from rpent.utils.rpc.http_rpc import HttpRpcClient


def make_policy_observation(raw: dict[str, Any], task: str) -> dict[str, Any]:
    """Encode a Franka TCP and Robotiq aperture for the LIBERO policy."""
    pose = np.asarray(raw["tcp_pose"], dtype=float)
    half_width = float(raw["gripper_width_m"]) / 2
    # Symmetric aperture is a proxy for the simulator's two finger joints.
    state = np.r_[
        pose[:3], Rotation.from_quat(pose[3:]).as_rotvec(), half_width, -half_width
    ]
    return {
        "observation.images.image2": resize_with_pad(raw["wrist_images"], 256, 256),
        "observation.state": state.astype(np.float32),
        "task": task,
    }


def run_policy(
    env: FrankaEnvClient,
    model: BaseVLAClient,
    task: str,
    *,
    chunks: int,
    steps_per_chunk: int | None,
    trace: TextIO,
) -> int:
    """Re-observe between timed native blocks and log the executed joint trace."""
    completed = 0
    with env.motion_session(policy=True):
        for chunk in range(chunks):
            observation = make_policy_observation(env.get_wrist_observation(), task)
            actions = model.predict(observation)
            result = env.smolvla_chunk_step(actions[:steps_per_chunk])
            record = {"chunk": chunk, **result}
            trace.write(json.dumps(record, allow_nan=False) + "\n")
            trace.flush()
            completed += result["actions_executed"]
    return completed


def main() -> None:
    """Own an inference subprocess and connect to an already running native Env."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--env-endpoint", required=True)
    parser.add_argument("--model-python", type=Path, required=True)
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--vlm-path", type=Path, required=True)
    parser.add_argument("--task", required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--device", default="cuda")
    parser.add_argument("--chunks", type=int, default=1)
    parser.add_argument("--steps-per-chunk", type=int)
    args = parser.parse_args()
    if args.chunks < 1 or (
        args.steps_per_chunk is not None and args.steps_per_chunk < 1
    ):
        parser.error("--chunks and --steps-per-chunk must be positive")

    env = FrankaEnvClient(
        HttpRpcClient(args.env_endpoint), reset_on_connect=False, disarm_on_close=False
    )
    args.output_dir.mkdir(parents=True, exist_ok=True)
    port = pick_free_port()
    log = args.output_dir / "smolvla.log"
    repo = get_repo_root()
    daemon = ProcessDaemon(
        "SmolVLA",
        [
            str(args.model_python.absolute()),
            str(repo / "rpent/robots/components/smolvla_server.py"),
            "--checkpoint",
            str(args.checkpoint.resolve()),
            "--vlm-path",
            str(args.vlm_path.resolve()),
            "--device",
            args.device,
            "--port",
            str(port),
            "--parent-watch",
        ],
        env_overrides={
            "PYTHONPATH": os.pathsep.join(
                filter(None, (str(repo), os.environ.get("PYTHONPATH")))
            ),
            "HF_HUB_OFFLINE": "1",
            "HF_HUB_DISABLE_TELEMETRY": "1",
        },
        log_path=str(log),
    )
    rpc = HttpRpcClient(f"http://127.0.0.1:{port}")
    trace_path = args.output_dir / "poses.jsonl"
    try:
        daemon.start()
        wait_for_ready(rpc, daemon=daemon, timeout_s=120)
        with trace_path.open("w", encoding="utf-8") as trace:
            completed = run_policy(
                env,
                BaseVLAClient(rpc),
                args.task,
                chunks=args.chunks,
                steps_per_chunk=args.steps_per_chunk,
                trace=trace,
            )
    finally:
        daemon.stop()
    print(json.dumps({"poses": str(trace_path), "steps_completed": completed}))


if __name__ == "__main__":
    main()
