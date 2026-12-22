#!/usr/bin/env python3
# Copyright 2026 The RPent Authors.

"""Calibrate one GELLO's assembly offsets in a known mechanical pose."""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path
from typing import Any

import numpy as np
from dual_franka_gello.gello import GelloConfig, GelloReader

ROBO_LAB_JOINT_SIGNS = np.array([1, 1, 1, 1, 1, -1, 1], dtype=float)
SINGLE_ARM_CALIBRATION_POSE = np.array(
    [0.0, 0.0, 0.0, -np.pi / 2, 0.0, np.pi / 2, 0.0], dtype=float
)
ASSEMBLY_STEP_RAD = np.pi / 2


def load_json(path: str | Path) -> dict[str, Any]:
    with Path(path).open(encoding="utf-8") as stream:
        value = json.load(stream)
    if not isinstance(value, dict):
        raise ValueError("calibration config root must be an object")
    return value


def determine_offsets(
    raw_positions_rad: np.ndarray,
    target_joints_rad: np.ndarray,
    joint_signs: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    """Choose the nearest pi/2 assembly branch and return residual errors."""
    raw = np.asarray(raw_positions_rad, dtype=float)
    target = np.asarray(target_joints_rad, dtype=float)
    signs = np.asarray(joint_signs, dtype=float)
    if raw.shape != (7,) or target.shape != (7,) or signs.shape != (7,):
        raise ValueError("raw positions, target joints, and signs must have length 7")
    if not np.isfinite(raw).all() or not np.isfinite(target).all():
        raise ValueError("calibration values must be finite")
    if not np.all(np.isin(signs, (-1.0, 1.0))):
        raise ValueError("joint signs must be -1 or 1")
    ideal_offsets = raw - target * signs
    offsets = np.round(ideal_offsets / ASSEMBLY_STEP_RAD) * ASSEMBLY_STEP_RAD
    residual = (raw - offsets) * signs - target
    return offsets, residual


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True)
    parser.add_argument("--side", choices=("left", "right"), required=True)
    parser.add_argument("--port", required=True)
    parser.add_argument("--report", required=True)
    parser.add_argument("--samples", type=int, default=40)
    parser.add_argument("--sample-period-s", type=float, default=0.02)
    parser.add_argument("--max-spread-deg", type=float, default=2.0)
    parser.add_argument("--max-residual-deg", type=float, default=35.0)
    args = parser.parse_args()
    if args.samples < 10:
        parser.error("--samples must be at least 10")
    if args.sample_period_s <= 0.0:
        parser.error("--sample-period-s must be positive")

    config = load_json(args.config)
    mapping = dict(config[args.side]["gello"])
    mapping["port"] = args.port
    mapping["joint_signs"] = ROBO_LAB_JOINT_SIGNS.astype(int).tolist()
    reader = GelloReader(GelloConfig.from_mapping(mapping))
    try:
        samples = []
        deadline = time.monotonic()
        while len(samples) < args.samples:
            try:
                samples.append(reader.raw_positions_rad()[:7])
            except RuntimeError:
                pass
            deadline += args.sample_period_s
            time.sleep(max(0.0, deadline - time.monotonic()))
    finally:
        reader.close()

    sample_array = np.asarray(samples)
    raw_median = np.median(sample_array, axis=0)
    spread = np.ptp(sample_array, axis=0)
    offsets, residual = determine_offsets(
        raw_median,
        SINGLE_ARM_CALIBRATION_POSE,
        ROBO_LAB_JOINT_SIGNS,
    )
    max_spread = float(np.max(np.abs(spread)))
    max_residual = float(np.max(np.abs(residual)))
    stable = bool(max_spread <= np.deg2rad(args.max_spread_deg))
    pose_valid = bool(max_residual <= np.deg2rad(args.max_residual_deg))
    report = {
        "side": args.side,
        "port": args.port,
        "sample_count": len(samples),
        "joint_signs": ROBO_LAB_JOINT_SIGNS.astype(int).tolist(),
        "calibration_pose_rad": SINGLE_ARM_CALIBRATION_POSE.tolist(),
        "raw_median_rad": raw_median.tolist(),
        "sample_spread_deg": np.degrees(spread).tolist(),
        "joint_offsets_rad": offsets.tolist(),
        "joint_offsets_pi_over_2": np.rint(offsets / ASSEMBLY_STEP_RAD)
        .astype(int)
        .tolist(),
        "residual_error_deg": np.degrees(residual).tolist(),
        "stable": stable,
        "pose_valid": pose_valid,
    }
    report_path = Path(args.report)
    report_path.parent.mkdir(parents=True, exist_ok=True)
    report_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    print(json.dumps(report, indent=2), flush=True)
    if not stable:
        print(
            f"REFUSED: GELLO moved during sampling; max spread "
            f"{np.degrees(max_spread):.2f} deg",
            file=sys.stderr,
        )
        return 2
    if not pose_valid:
        print(
            f"REFUSED: pose is not close enough to the known calibration pose; "
            f"max residual {np.degrees(max_residual):.2f} deg",
            file=sys.stderr,
        )
        return 3
    print("CALIBRATION ACCEPTED", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
