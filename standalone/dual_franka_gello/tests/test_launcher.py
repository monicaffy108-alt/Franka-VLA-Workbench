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

"""Verify launcher ownership and shutdown with real sockets and mock arms only."""

from __future__ import annotations

import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_daemon_socket import BINARY, CONFIG, start, state, stop  # noqa: E402

PACKAGE = CONFIG.parents[1]
sys.path.insert(0, str(PACKAGE / "python"))
from start_dual_teleop import launch  # noqa: E402

pytestmark = pytest.mark.skipif(
    not BINARY.exists(), reason="build the arm daemon first"
)


@pytest.fixture
def setup(tmp_path):
    config = {
        "startup_timeout_s": 2.0,
        "left": {"socket": str(tmp_path / "left.sock")},
        "right": {"socket": str(tmp_path / "right.sock")},
    }
    commands = {
        side: [
            str(BINARY),
            "--config",
            str(CONFIG),
            "--socket",
            cfg["socket"],
            "--mock",
        ]
        for side, cfg in config.items()
        if side in ("left", "right")
    }
    return config, commands, tmp_path


def assert_gone(config, output):
    for side in ("left", "right"):
        assert not Path(config[side]["socket"]).exists()
    for line in output.splitlines():
        if "daemon PID=" in line:
            pid = int(line.split("PID=")[1].split()[0])
            assert not Path(f"/proc/{pid}").exists()


@pytest.mark.parametrize("diagnostics", [True, False])
def test_coordinator_runs_after_readiness_and_normal_quit_cleans_up(
    setup, capsys, diagnostics
):
    config, commands, tmp_path = setup
    # A tiny coordinator exercises normal q order: stop arms, then exit Python.
    script = tmp_path / "coordinator.py"
    script.write_text(
        f"import sys, time\nsys.path.insert(0, {str(PACKAGE / 'python')!r})\n"
        "from dual_franka_gello.client import ArmClient\n"
        f"clients = [ArmClient(p) for p in {[config[s]['socket'] for s in ('left', 'right')]!r}]\n"
        "for client in clients:\n"
        "    state = client.claim()\n"
        "    assert state['ready'] and state['state_sequence'] > 0\n"
        "for client in clients: client.stop()\n"
        "time.sleep(0.15)\n"
    )
    assert (
        launch(
            commands,
            [sys.executable, str(script)],
            config,
            tmp_path,
            diagnostics=diagnostics,
        )
        == 0
    )
    assert_gone(config, capsys.readouterr().out)
    assert (tmp_path / "host.jsonl").exists() == diagnostics
    for side in ("left", "right"):
        path = tmp_path / f"{side}.timing.jsonl"
        assert path.exists() == diagnostics
        if diagnostics:
            records = [json.loads(line) for line in path.read_text().splitlines()]
            assert records[0]["retained_samples"] > 0
            assert records[0]["control_tid"] > 0
            assert records[0]["fault_code"] == 0


def test_failed_daemon_cleans_peer_without_launching_coordinator(setup, capsys):
    config, commands, tmp_path = setup
    commands["right"] = [sys.executable, "-c", "raise SystemExit(9)"]
    marker = tmp_path / "must-not-run"
    command = [sys.executable, "-c", f"open({str(marker)!r}, 'w').close()"]
    assert launch(commands, command, config, tmp_path) == 1
    assert not marker.exists()
    assert_gone(config, capsys.readouterr().out)


def test_existing_right_daemon_is_preserved_and_left_not_started(setup):
    config, commands, tmp_path = setup
    endpoint = Path(config["right"]["socket"])
    existing = start(endpoint)
    try:
        session = state(endpoint)["session"]
        with pytest.raises(RuntimeError, match="已有 daemon"):
            launch(commands, [sys.executable, "-c", "pass"], config, tmp_path)
        assert not Path(config["left"]["socket"]).exists()
        assert existing.poll() is None
        assert state(endpoint)["session"] == session
    finally:
        stop(existing)


@pytest.mark.parametrize("action", ["interrupt", "peer_failure"])
def test_live_session_cleanup(setup, action):
    config, commands, tmp_path = setup
    marker = tmp_path / "coordinator-ready"
    script = tmp_path / "coordinator.py"
    script.write_text(
        "import signal, time\n"
        "signal.signal(signal.SIGINT, lambda *_: exit(0))\n"
        f"open({str(marker)!r}, 'w').close()\n"
        "while True: time.sleep(.05)\n"
    )
    harness = tmp_path / "harness.py"
    harness.write_text(
        f"import sys\nsys.path.insert(0, {str(PACKAGE / 'python')!r})\n"
        "from pathlib import Path\nfrom start_dual_teleop import launch\n"
        f"sys.exit(launch({commands!r}, {[sys.executable, str(script)]!r}, "
        f"{config!r}, Path({str(tmp_path)!r})))\n"
    )
    with (tmp_path / "launcher.log").open("w+") as log:
        process = subprocess.Popen(
            [sys.executable, str(harness)],
            stdout=log,
            stderr=log,
            start_new_session=True,
        )
        try:
            deadline = time.monotonic() + 5
            while not marker.exists():
                assert process.poll() is None
                assert time.monotonic() < deadline
                time.sleep(0.02)
            if action == "interrupt":
                process.send_signal(signal.SIGINT)
            else:
                output = (tmp_path / "launcher.log").read_text()
                line = next(
                    line
                    for line in output.splitlines()
                    if line.startswith("right daemon PID=")
                )
                os.kill(int(line.split("PID=")[1].split()[0]), signal.SIGKILL)
            code = process.wait(timeout=8)
            assert code == (130 if action == "interrupt" else 1)
            output = (tmp_path / "launcher.log").read_text()
            if action == "peer_failure":
                # SIGKILL leaves a stale endpoint; the launcher must not unlink it.
                config = {**config, "right": {"socket": str(tmp_path / "unused.sock")}}
            assert_gone(config, output)
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGTERM)
                process.wait(timeout=8)


def test_dry_run_from_another_directory(tmp_path):
    result = subprocess.run(
        [str(PACKAGE / "start.sh"), "--dry-run"],
        cwd=tmp_path,
        capture_output=True,
        text=True,
        timeout=5,
    )
    assert result.returncode == 0, result.stderr
    assert "--robot 172.16.0.10" in result.stdout
    assert "--robot 172.16.0.30" in result.stdout
    assert "teleop.calibrated.json" in result.stdout
    assert "PID=" not in result.stdout
    # The default calibrated config remains the source of socket endpoints.
    config = json.loads((PACKAGE / "config/teleop.calibrated.json").read_text())
    assert config["left"]["socket"] in result.stdout


def test_coordinator_failure_prints_arm_log_details(setup, capsys):
    config, commands, tmp_path = setup
    command = [sys.executable, "-c", "raise SystemExit(7)"]
    assert launch(commands, command, config, tmp_path) == 7
    output = capsys.readouterr()
    assert "left 日志末尾" in output.err
    assert "right 日志末尾" in output.err
    assert "arm daemon listening" in output.err
    assert_gone(config, output.out)


def test_pair_home_track_hold_resume_with_real_coordinator(setup, capsys):
    config, commands, tmp_path = setup
    script = tmp_path / "pair_flow.py"
    script.write_text(
        f"import sys\nsys.path.insert(0, {str(PACKAGE / 'python')!r})\n"
        f"sockets = {[config[s]['socket'] for s in ('left', 'right')]!r}\n"
        """
import time
import numpy as np
from dual_franka_gello.client import ArmClient
from dual_franka_gello.coordinator import CoordinatorConfig, DualTeleopCoordinator

class Leader:
    def __init__(self, q):
        self.value = np.r_[q, 0.0]
    def read(self):
        return self.value.copy()
    def close(self):
        pass

clients = [ArmClient(path) for path in sockets]
initial = [client.state()['q'] for client in clients]
leaders = [Leader(q) for q in initial]
coordinator = DualTeleopCoordinator(
    *clients, *leaders, CoordinatorConfig(), home_targets=tuple(initial))
try:
    coordinator.connect()
    for _ in range(5):
        coordinator.hold()
        time.sleep(.01)
    coordinator.start_home()
    deadline = time.monotonic() + 3
    while not coordinator.home_once():
        assert time.monotonic() < deadline, 'mock startup home timed out'
        time.sleep(.01)
    for _ in range(5):
        coordinator.hold()
        time.sleep(.01)
    assert coordinator.startup_home_complete
    held = [client.state()['q_reference'] for client in clients]
    leaders[1].value[0] += .8
    coordinator.enable()
    for _ in range(15):
        assert not coordinator.alignment_once()
        for client, reference in zip(clients, held):
            assert np.allclose(client.state()['q_reference'], reference)
        time.sleep(.01)
    leaders[1].value[0] -= .8
    assert coordinator.alignment_once()
    for _ in range(5):
        coordinator.hold()
        time.sleep(.01)
    for leader in leaders:
        leader.value[0] += .02
    for _ in range(2):
        coordinator.enable()
        for _ in range(15):
            coordinator.command_once()
            time.sleep(.01)
        coordinator.hold()
        deadline = time.monotonic() + 2
        while True:
            states = coordinator.refresh_states()
            if all(s['hold_ready'] for s in states):
                break
            assert time.monotonic() < deadline, 'mock hold timed out'
            coordinator.hold()
            time.sleep(.01)
        assert all(s['q'][0] > q[0] for s, q in zip(states, initial))
finally:
    coordinator.close()
"""
    )
    assert launch(commands, [sys.executable, str(script)], config, tmp_path) == 0
    assert_gone(config, capsys.readouterr().out)


@pytest.mark.parametrize("script", ["start.sh", "start_mujoco.sh"])
def test_stop_after_forwarded_in_dry_run(tmp_path, script):
    result = subprocess.run(
        [str(PACKAGE / script), "--dry-run", "--stop-after-s", "15"],
        cwd=tmp_path,
        capture_output=True,
        text=True,
        timeout=5,
    )
    assert result.returncode == 0, result.stderr
    assert "--stop-after-s 15" in result.stdout
    assert "PID=" not in result.stdout


def test_timed_pause_keeps_mock_daemons_alive_until_explicit_quit(setup, capsys):
    config, commands, tmp_path = setup
    full_config = json.loads((PACKAGE / "config/teleop.calibrated.json").read_text())
    for side in ("left", "right"):
        full_config[side]["socket"] = config[side]["socket"]
    config_path = tmp_path / "teleop.json"
    config_path.write_text(json.dumps(full_config))
    closed_marker = tmp_path / "readers_closed"
    script = tmp_path / "timed_coordinator.py"
    script.write_text(
        f"import sys\nsys.path.insert(0, {str(PACKAGE / 'python')!r})\n"
        "import numpy as np\nfrom pathlib import Path\nimport run_dual_teleop as runner\n"
        "readers = []\n"
        "class Leader:\n"
        "    def __init__(self, config):\n"
        "        self.closed = False\n        readers.append(self)\n"
        "    def read(self): return np.zeros(8)\n"
        "    def close(self): self.closed = True\n"
        "runner.GelloReader = Leader\n"
        "from dual_franka_gello.coordinator import TeleopMode\n"
        "original_timer = runner.SessionTimer\n"
        "commands_queue = None\n"
        "observations = []\n"
        "def operator_input(commands, stop):\n"
        "    global commands_queue\n    commands_queue = commands\n    stop.wait()\n"
        "runner.operator_input = operator_input\n"
        "class ObservedTimer(original_timer):\n"
        "    def pause_if_expired(self, coordinator):\n"
        "        paused = super().pause_if_expired(coordinator)\n"
        "        if paused:\n"
        "            assert coordinator.mode is TeleopMode.HOLDING\n"
        "            assert not coordinator.exit_after_home\n"
        "            assert all(not reader.closed for reader in readers)\n"
        "            observations.append('paused')\n"
        "        elif observations == ['paused'] and commands_queue is not None:\n"
        "            assert coordinator.mode is TeleopMode.HOLDING\n"
        "            assert all(not state.get('stopping') for state in coordinator.refresh_states())\n"
        "            observations.append('alive_after_pause')\n"
        "            commands_queue.put('q')\n"
        "        return paused\n"
        "runner.SessionTimer = ObservedTimer\n"
        f"sys.argv = ['run_dual_teleop', '--config', {str(config_path)!r}, '--stop-after-s', '0.25']\n"
        "result = runner.main()\n"
        "assert result == 0\n"
        "assert observations == ['paused', 'alive_after_pause']\n"
        "assert len(readers) == 2 and all(reader.closed for reader in readers)\n"
        f"Path({str(closed_marker)!r}).write_text('closed')\n"
    )
    assert launch(commands, [sys.executable, str(script)], config, tmp_path) == 0
    assert closed_marker.read_text() == "closed"
    assert_gone(config, capsys.readouterr().out)


def test_hand_speed_override_only_reaches_daemons_and_preserves_config(tmp_path):
    paths = [PACKAGE / f"config/arm.{side}.json" for side in ("left", "right")]
    original = [path.read_bytes() for path in paths]
    result = subprocess.run(
        [
            str(PACKAGE / "start.sh"),
            "--dry-run",
            "--hand-speed",
            "0.06",
            "--stop-after-s",
            "60",
        ],
        cwd=tmp_path,
        capture_output=True,
        text=True,
        timeout=5,
    )
    assert result.returncode == 0, result.stderr
    lines = result.stdout.splitlines()
    for side in ("left", "right"):
        assert "--hand-speed 0.06" in next(
            line for line in lines if line.startswith(f"{side}:")
        )
    coordinator = next(line for line in lines if line.startswith("coordinator:"))
    assert "--hand-speed" not in coordinator
    assert "--stop-after-s 60" in coordinator
    assert [path.read_bytes() for path in paths] == original


@pytest.mark.parametrize("value", ["0", "-0.1", "nan", "inf", "invalid"])
def test_invalid_hand_speed_rejected_before_startup(tmp_path, value):
    result = subprocess.run(
        [str(PACKAGE / "start.sh"), f"--hand-speed={value}"],
        cwd=tmp_path,
        capture_output=True,
        text=True,
        timeout=5,
    )
    assert result.returncode == 2
    assert "Hand speed must be finite and positive" in result.stderr
    assert "PID=" not in result.stdout


def test_kernel_probe_failure_does_not_start_arms(setup, monkeypatch):
    import start_dual_teleop as launcher

    config, commands, tmp_path = setup
    monkeypatch.setattr(launcher, "network_routes", lambda addresses: (["test0"], []))
    closed = []

    class FailingRecorder:
        def __init__(self, *args):
            pass

        def start(self):
            raise RuntimeError("required tracepoint unavailable")

        def freeze(self):
            pass

        def close(self):
            closed.append(True)

    monkeypatch.setattr(launcher, "KernelRecorder", FailingRecorder)
    assert (
        launch(
            commands,
            [sys.executable, "-c", "pass"],
            config,
            tmp_path,
            trace_kernel=True,
        )
        == 1
    )
    assert closed == [True]
    assert not (tmp_path / "left.log").exists()
    assert not (tmp_path / "right.log").exists()
