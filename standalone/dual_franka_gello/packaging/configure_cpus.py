#!/usr/bin/python3
# Copyright 2026 The RPent Authors. SPDX-License-Identifier: Apache-2.0
"""Choose host-specific control CPUs; no processes or robot connections are started."""

import argparse
import json
import os
from pathlib import Path

root = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--left", required=True, type=int)
parser.add_argument("--right", required=True, type=int)
args = parser.parse_args()
available = os.sched_getaffinity(0)
if args.left == args.right or not {args.left, args.right} <= available:
    parser.error(f"Choose two distinct allowed CPUs from {sorted(available)}")
for side, cpu in [("left", args.left), ("right", args.right)]:
    path = root / f"standalone/dual_franka_gello/config/arm.{side}.json"
    value = json.loads(path.read_text())
    value["realtime"]["control_cpu"] = cpu
    value["realtime"]["priority"] = 99
    path.write_text(json.dumps(value, indent=2) + "\n")
    print(f"{side}: CPU {cpu}, FIFO 99; config updated, hardware untouched")
