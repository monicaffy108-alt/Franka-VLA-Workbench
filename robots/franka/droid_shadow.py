# Copyright 2026 The RPent Authors. Apache-2.0.
"""Replay observation/actions through the DROID adapter without a hardware bridge."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from robots.franka.droid_actions import DroidActionAdapter
from robots.franka.runtime_config import load_robot_config
from rpent.robots.components.pi05_vla_client import Pi05VLAClient
from rpent.utils.rpc.http_rpc import HttpRpcClient


def main() -> None:
    """Write hypothetical targets; model inference requires an explicit endpoint."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot-config", type=Path, required=True)
    parser.add_argument("--robot-ip", required=True)
    parser.add_argument("--observation", type=Path, required=True)
    parser.add_argument("--prompt", required=True)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--actions", type=Path, help="Saved [15,8] policy output")
    source.add_argument("--vla-endpoint", help="Explicit opt-in to model inference")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    config = load_robot_config(args.robot_config, robot_ip=args.robot_ip)
    settings = config["native_control"]
    root = Path(__file__).resolve().parents[2]
    bridge_path = Path(settings["pi05_bridge"]["config"])
    if not bridge_path.is_absolute():
        bridge_path = root / bridge_path
    bridge = json.loads(bridge_path.read_text())
    adapter = DroidActionAdapter(
        dict(settings.get("droid_actions", {})),
        bridge,
        control_hz=float(settings["pi05_bridge"]["control_hz"]),
    )
    with np.load(args.observation, allow_pickle=False) as data:
        observation = {
            key: data[key] for key in ("main_images", "wrist_images", "states")
        }
    observation["task_descriptions"] = args.prompt
    # Validate the observation even when replaying a saved action chunk.
    Pi05VLAClient(None, embodiment="droid").encode_obs(observation)
    if args.actions:
        actions = np.load(args.actions, allow_pickle=False)
        remote_status = None
    else:
        client = Pi05VLAClient(HttpRpcClient(args.vla_endpoint), embodiment="droid")
        remote_status = client.status()
        actions = client.predict(observation)
    if (
        actions.shape != (15, 8)
        or actions.dtype.kind not in "fiu"
        or not np.isfinite(actions).all()
    ):
        raise ValueError("Shadow policy actions must be finite numeric [15,8]")
    q = observation["states"][:7]
    hypothetical = []
    for row in actions[: adapter.execution_horizon]:
        # Independent mappings at one captured state, not a predicted trajectory.
        # The live executor instead samples new measured joints for each row.
        target, width = adapter.targets(row, q)
        hypothetical.append({"q_target": target.tolist(), "gripper_width_m": width})
    report = {
        "scope": "offline_mapping_shadow_no_hardware_control",
        "robot_ip": args.robot_ip,
        "observation_file": str(args.observation),
        "actions_file": str(args.actions) if args.actions else None,
        "actual_model_inference_requested": args.vla_endpoint is not None,
        "remote_status": remote_status,
        "remote_semantic_contract_verified": False,
        "feedback_mode": "fixed_captured_joints_not_physical_tracking",
        "contract": adapter.metadata(),
        "predicted_shape": list(actions.shape),
        "steps_selected": len(hypothetical),
        "steps_discarded": len(actions) - len(hypothetical),
        "measured_q": q.tolist(),
        "hypothetical_targets_from_single_observation": hypothetical,
        "robot_motion_sent": False,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x") as stream:
        stream.write(json.dumps(report, indent=2) + "\n")
    print(
        f"Shadow report: {args.output}; {len(hypothetical)} targets, no hardware control"
    )


if __name__ == "__main__":
    main()
