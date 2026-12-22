#!/usr/bin/python3
# Copyright 2026 The RPent Authors. SPDX-License-Identifier: Apache-2.0
"""Read-only deployment checks: no FCI session, motion or network changes."""

import json
import os
import resource
import subprocess
import sys
from pathlib import Path

root = Path(__file__).resolve().parent
failures = []


def check(ok, label):
    print(("OK   " if ok else "FAIL ") + label)
    if not ok:
        failures.append(label)


rt = Path("/sys/kernel/realtime")
check(
    rt.exists() and rt.read_text().strip() == "1",
    "PREEMPT_RT kernel: " + os.uname().release,
)
check(resource.getrlimit(resource.RLIMIT_RTPRIO)[0] >= 99, "current login rtprio >= 99")
check(
    resource.getrlimit(resource.RLIMIT_MEMLOCK)[0] == resource.RLIM_INFINITY,
    "current login memlock unlimited",
)
check(
    (root / "build/dual_franka_gello/dual_franka_arm_daemon").is_file(), "daemon built"
)
check((root / ".venv/bin/python").is_file(), "Python environment installed")
config = json.loads(
    (root / "standalone/dual_franka_gello/config/teleop.calibrated.json").read_text()
)
cpus = []
for side, ip in [("left", "172.16.0.10"), ("right", "172.16.0.30")]:
    arm = json.loads(
        (root / f"standalone/dual_franka_gello/config/arm.{side}.json").read_text()
    )
    cpu = arm["realtime"]["control_cpu"]
    cpus.append(cpu)
    check(cpu in os.sched_getaffinity(0), f"{side} control CPU {cpu} available")
    check(arm["realtime"]["priority"] == 99, f"{side} FIFO priority 99 configured")
    port = Path(config[side]["gello"]["port"])
    check(
        port.exists() and os.access(port, os.R_OK | os.W_OK),
        f"{side} GELLO accessible: {port}",
    )
    if port.exists():
        latency = (
            Path("/sys/bus/usb-serial/devices") / port.resolve().name / "latency_timer"
        )
        print(
            f"INFO {side} USB latency: "
            + (
                latency.read_text().strip() + " ms"
                if latency.exists()
                else "not exposed"
            )
        )
    try:
        result = subprocess.run(
            ["ip", "-j", "route", "get", ip], capture_output=True, text=True, check=True
        )
        route = json.loads(result.stdout)[0]
        check("dev" in route, f"{side} route {ip}: {route}")
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        check(False, f"{side} route lookup: {exc}")
check(len(set(cpus)) == 2, "separate control CPUs")
print(
    "Route presence does not prove FCI connectivity or realtime network readiness. Startup separately validates NIC scheduling."
)
sys.exit(bool(failures))
