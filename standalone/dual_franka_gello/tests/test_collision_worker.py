# Copyright 2026 The RPent Authors.
# SPDX-License-Identifier: Apache-2.0
"""Real monitor subprocess with local samples only; no FCI or GELLO access."""

import json
import os
import socket
import subprocess
import sys
import time
from pathlib import Path

import pytest

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "python"))
from dual_franka_gello.collision import (  # noqa: E402
    CollisionConfig,
    CollisionProcess,
    send_latest,
)


@pytest.mark.parametrize("blocked_log", [False, True])
@pytest.mark.parametrize("invalid_sample", [False, True])
def test_monitor_keeps_checking_with_blocked_log(tmp_path, blocked_log, invalid_sample):
    pytest.importorskip("mujoco")
    pytest.importorskip("dm_control")
    config = tmp_path / "collision.json"
    config.write_text(json.dumps(vars(CollisionConfig(viewer=False))))
    script = tmp_path / "worker.py"
    script.write_text(
        "import run_collision_monitor as monitor\n"
        # Offline test needs neither FIFO privileges nor a display. All data and
        # event-loop behavior remains the production implementation.
        "monitor.set_monitor_scheduling = lambda cpus: None\n"
        "raise SystemExit(monitor.main())\n"
    )
    parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
    read_fd, write_fd = os.pipe()
    os.set_blocking(read_fd, False)
    os.set_blocking(write_fd, False)
    if blocked_log:
        try:
            while True:
                os.write(write_fd, b"x" * 4096)
        except BlockingIOError:
            pass
    os.set_blocking(write_fd, True)
    process = None
    try:
        process = subprocess.Popen(
            [
                sys.executable,
                str(script),
                "--fd",
                str(child.fileno()),
                "--config",
                str(config),
                "--cpus",
                str(min(os.sched_getaffinity(0))),
            ],
            pass_fds=(child.fileno(),),
            stdout=write_fd,
            stderr=write_fd,
            env={
                **os.environ,
                "PYTHONPATH": str(PACKAGE / "python"),
                "OPENBLAS_NUM_THREADS": "1",
                "OMP_NUM_THREADS": "1",
            },
        )
        child.close()
        parent.settimeout(10)
        assert json.loads(parent.recv(65536))["op"] == "ready"
        parent.settimeout(0.3)
        q = [0, -0.62831853, 0, -2.51327412, 0, 1.88495559, 0.78539816]
        for sequence in range(1, 76):
            stamp = time.monotonic()
            assert send_latest(
                parent,
                {
                    "op": "sample",
                    "sequence": sequence,
                    "sample_mono_s": stamp,
                    "q": [q, q],
                    "width": [0.08, 0.08],
                },
            )
            report = json.loads(parent.recv(65536))
            assert report["sequence"] == sequence
            assert report["sample_mono_s"] == stamp
            assert not report["collision"]
            assert time.monotonic() - stamp < 0.3
            time.sleep(0.01)
            if not blocked_log:
                try:
                    os.read(read_fd, 65536)
                except BlockingIOError:
                    pass
        if invalid_sample:
            parent.send(b"[]")
        else:
            process.terminate()
        process.wait(timeout=3)
        assert process.returncode == (
            1 if invalid_sample else 0
        )  # even if its logging writer remains stuck
    finally:
        if process is not None and process.poll() is None:
            process.kill()
            process.wait(timeout=3)
        child.close()
        parent.close()
        os.close(read_fd)
        os.close(write_fd)


def test_startup_cancellation_reaps_pending_worker(tmp_path, monkeypatch):
    # Replace only the worker executable with an unready sleeper, retaining
    # ownership/session handling in CollisionProcess and normal Popen behavior.
    import dual_franka_gello.collision as collision

    started = time.monotonic()
    children = []
    popen = subprocess.Popen

    def sleeper(command, **kwargs):
        process = popen([sys.executable, "-c", "import time;time.sleep(30)"], **kwargs)
        children.append(process)
        return process

    monkeypatch.setattr(collision.subprocess, "Popen", sleeper)
    with pytest.raises(InterruptedError, match="cancelled"):
        CollisionProcess(
            vars(CollisionConfig(viewer=False)),
            [min(os.sched_getaffinity(0))],
            tmp_path,
            cancelled=lambda: time.monotonic() - started > 0.15,
        )
    assert len(children) == 1 and children[0].poll() is not None
    assert time.monotonic() - started < 2
