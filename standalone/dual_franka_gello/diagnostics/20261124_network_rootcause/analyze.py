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

import json
import re
from pathlib import Path

ROOT = Path(
    "/home/chiangkaishek/RPent/standalone/dual_franka_gello/diagnostics/20261124_network_rootcause"
)


def stats(values):
    values = sorted(values)
    if not values:
        return {"n": 0}
    return {
        "n": len(values),
        "mean": sum(values) / len(values),
        "max": max(values),
        **{
            f"p{p}": values[min(len(values) - 1, int(len(values) * p / 100))]
            for p in [50, 95, 99, 99.9]
        },
    }


result = {}
for path in sorted(ROOT.glob("*.ping")):
    text = path.read_text()
    vals = [float(m) for m in re.findall(r" time=([\d.]+) ms", text)]
    summary = stats(vals)
    summary.update(
        over_1ms=sum(v > 1 for v in vals),
        over_2ms=sum(v > 2 for v in vals),
        ping_summary="\n".join(text.splitlines()[-3:]),
    )
    result[path.name] = summary
pattern = re.compile(r"\[(\d+)\].*? (\d+\.\d+): (\w+): (.*)")
for path in sorted(ROOT.glob("*.trace")):
    pending = None
    woken = None
    delays = []
    wake_delays = []
    window = []
    events = 0
    # Each CPU has its own overwrite ring. A wakeup retained on another CPU
    # may predate CPU16's retained switches: never pair across that lost window.
    start = None
    for line in path.open():
        match = pattern.search(line)
        if match and int(match[1]) == 16:
            start = float(match[2])
            break
    for line in path.open():
        m = pattern.search(line)
        if not m:
            continue
        cpu, t, event, data = m.groups()
        t = float(t)
        cpu = int(cpu)
        if start is None or t < start:
            continue
        if cpu == 16:
            if not window:
                window.append(t)
            events += 1
            end = t
            if "NET_RX" in data:
                if event == "softirq_raise" and pending is None:
                    pending = t
                elif event == "softirq_entry" and pending is not None:
                    delays.append((t - pending) * 1000)
                    pending = None
        if event == "sched_wakeup" and re.search(r"\bpid=114\b", data):
            woken = t
        if (
            event == "sched_switch"
            and re.search(r"\bnext_pid=114\b", data)
            and woken is not None
        ):
            wake_delays.append((t - woken) * 1000)
            woken = None
    result[path.name] = {
        "cpu16_events": events,
        "window_s": [window[0], end] if window else [],
        "net_rx_raise_to_entry_ms": stats(delays),
        "ksoftirqd_wakeup_to_run_ms": stats(wake_delays),
        "net_rx_over_1ms": sum(d > 1 for d in delays),
        "net_rx_over_2ms": sum(d > 2 for d in delays),
    }
(ROOT / "analysis.json").write_text(json.dumps(result, indent=2))
for name, value in result.items():
    print(name, json.dumps(value))
