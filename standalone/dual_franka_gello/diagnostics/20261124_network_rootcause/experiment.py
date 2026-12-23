# Copyright 2026 The RPent Authors.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Bounded ICMP-only scheduling experiment; restore all scheduler changes."""

import json
import os
import signal
import subprocess
import time
import uuid
from pathlib import Path

OUT = Path(
    "/home/chiangkaishek/RPent/standalone/dual_franka_gello/diagnostics/20261124_network_rootcause"
)
UID = 1000
GID = 1000
NIC = "enp2s0"
TID = 114
CPU = 16
IRQ = 151
children = []
trace = None
original = None
results = {"scope": "ICMP only; no robot control or recovery", "phases": []}


def guard():
    for proc in Path("/proc").iterdir():
        if not proc.name.isdecimal():
            continue
        try:
            args = (proc / "cmdline").read_bytes().split(b"\0")
        except OSError:
            continue
        if (
            args
            and Path(os.fsdecode(args[0])).name
            in {
                "dual_franka_arm_daemon",
                "robolab_pi05_franka_bridge",
                "pi05_franka_bridge",
            }
            and b"--mock" not in args
        ):
            raise RuntimeError("Live robot process detected; refusing experiment")
    if Path(f"/proc/{TID}/comm").read_text().strip() != "ksoftirqd/16":
        raise RuntimeError("Kernel thread identity mismatch")
    if Path(f"/proc/irq/{IRQ}/effective_affinity_list").read_text().strip() != str(CPU):
        raise RuntimeError("IRQ CPU moved")


def write(name, text):
    fd = os.open(
        OUT / name, os.O_WRONLY | os.O_CREAT | os.O_TRUNC | os.O_NOFOLLOW, 0o644
    )
    with os.fdopen(fd, "w") as f:
        f.write(text)
        os.fchown(f.fileno(), UID, GID)


def set_trace(name, value):
    (trace / name).write_text(value)


def ping_setup(cpu):
    def setup():
        os.sched_setaffinity(0, {cpu})
        os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(80))
        os.setgroups([])
        os.setgid(GID)
        os.setuid(UID)

    return setup


def abort(signum, frame):
    raise KeyboardInterrupt(f"signal {signum}")


if os.geteuid() != 0:
    raise SystemExit("Administrator authorization required")
for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP, signal.SIGALRM):
    signal.signal(sig, abort)
signal.alarm(100)
try:
    guard()
    original = (os.sched_getscheduler(TID), os.sched_getparam(TID).sched_priority)
    if original != (os.SCHED_OTHER, 0):
        raise RuntimeError(f"Unexpected baseline scheduling: {original}")
    identity = Path(f"/proc/{TID}/stat").read_text().rsplit(")", 1)[1].split()[19]
    results.update(
        original=original,
        tid=TID,
        irq=IRQ,
        irq_cpu=CPU,
        boot_id=Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
        wall_s=time.time(),
        mono_s=time.monotonic(),
        ping_policy="FIFO80, CPUs4/6",
    )
    trace = Path("/sys/kernel/tracing/instances") / ("dfg-ab-" + uuid.uuid4().hex)
    trace.mkdir()
    set_trace("tracing_on", "0")
    set_trace("trace_clock", "mono")
    set_trace("buffer_size_kb", "2048")
    set_trace("options/overwrite", "1")
    for event, filt in {
        "sched/sched_switch": f"prev_pid == {TID} || next_pid == {TID}",
        "sched/sched_wakeup": f"pid == {TID}",
        "irq/irq_handler_entry": f"irq == {IRQ}",
        "irq/irq_handler_exit": f"irq == {IRQ}",
        "irq/softirq_raise": "vec == 3",
        "irq/softirq_entry": "vec == 3",
        "irq/softirq_exit": "vec == 3",
        "net/netif_receive_skb": f'name == "{NIC}"',
    }.items():
        set_trace(f"events/{event}/filter", filt)
        set_trace(f"events/{event}/enable", "1")
    for name, policy, priority in [
        ("A-normal", os.SCHED_OTHER, 0),
        ("B-fifo99", os.SCHED_FIFO, 99),
        ("A2-restored", os.SCHED_OTHER, 0),
        ("B2-fifo99", os.SCHED_FIFO, 99),
        ("A3-restored", os.SCHED_OTHER, 0),
    ]:
        guard()
        os.sched_setscheduler(TID, policy, os.sched_param(priority))
        if (os.sched_getscheduler(TID), os.sched_getparam(TID).sched_priority) != (
            policy,
            priority,
        ):
            raise RuntimeError("Scheduler verification failed")
        set_trace("trace", "")
        set_trace("tracing_on", "1")
        phase = {
            "name": name,
            "policy": policy,
            "priority": priority,
            "started_mono_s": time.monotonic(),
            "wall_s": time.time(),
        }
        streams = []
        print("BEGIN", name, flush=True)
        for side, addr, cpu in [
            ("left", "172.16.0.10", 4),
            ("right", "172.16.0.30", 6),
        ]:
            fd = os.open(
                OUT / f"{name}-{side}.ping",
                os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW,
                0o644,
            )
            os.fchown(fd, UID, GID)
            stream = os.fdopen(fd, "w")
            streams.append(stream)
            cmd = [
                "/usr/bin/ping",
                "-n",
                "-D",
                "-i",
                "0.002",
                "-s",
                "2400",
                "-c",
                "4000",
                "-w",
                "14",
                addr,
            ]
            child = subprocess.Popen(
                cmd,
                stdout=stream,
                stderr=subprocess.STDOUT,
                preexec_fn=ping_setup(cpu),
                env={"PATH": "/usr/bin:/bin", "LANG": "C"},
            )
            children.append(child)
        for child in children:
            child.wait(timeout=18)
        phase["exit_codes"] = [c.returncode for c in children]
        children.clear()
        for stream in streams:
            stream.close()
        set_trace("tracing_on", "0")
        phase["ended_mono_s"] = time.monotonic()
        write(f"{name}.trace", (trace / "trace").read_text())
        phase["trace_stats"] = {
            p.parent.name: p.read_text() for p in (trace / "per_cpu").glob("cpu*/stats")
        }
        results["phases"].append(phase)
        write("ab-results.json", json.dumps(results, indent=2))
        print("END", name, phase["exit_codes"], flush=True)
except BaseException as exc:
    results["error"] = repr(exc)
    print("EXPERIMENT ERROR", repr(exc), flush=True)
finally:
    for child in children:
        if child.poll() is None:
            child.terminate()
    for child in children:
        try:
            child.wait(timeout=3)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait()
    if original is not None:
        try:
            actual_id = (
                Path(f"/proc/{TID}/stat").read_text().rsplit(")", 1)[1].split()[19]
            )
            if actual_id != identity:
                raise RuntimeError("Kernel thread identity changed before rollback")
            os.sched_setscheduler(TID, original[0], os.sched_param(original[1]))
            results["restored"] = [
                os.sched_getscheduler(TID),
                os.sched_getparam(TID).sched_priority,
            ]
        except BaseException as exc:
            results["rollback_error"] = repr(exc)
    if trace is not None and trace.exists():
        set_trace("tracing_on", "0")
        set_trace("events/enable", "0")
        trace.rmdir()
    write("ab-results.json", json.dumps(results, indent=2))
    print("RESTORED", results.get("restored"), flush=True)
if "error" in results or "rollback_error" in results:
    raise SystemExit(1)
