# Copyright 2026 The RPent Authors.
# SPDX-License-Identifier: Apache-2.0
"""Blocked output must not block HOLD heartbeats or interpreter shutdown."""

import logging
import os
import subprocess
import sys
import time
from pathlib import Path

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "python"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from dual_franka_gello.console_output import AsyncConsole, queued_console  # noqa: E402
from dual_franka_gello.coordinator import LOGGER, TeleopMode  # noqa: E402
from test_coordinator import build  # noqa: E402


def fill_pipe(fd):
    os.set_blocking(fd, False)
    try:
        while True:
            os.write(fd, b"x" * 4096)
    except BlockingIOError:
        pass
    finally:
        os.set_blocking(fd, True)


def drain(fd):
    os.set_blocking(fd, False)
    try:
        while os.read(fd, 65536):
            pass
    except BlockingIOError:
        pass


def test_full_queue_drops_output_and_close_has_bounded_wait():
    rfd, wfd = os.pipe()
    fill_pipe(wfd)
    console = AsyncConsole(wfd, wfd, capacity=8)
    try:
        began = time.monotonic()
        for _ in range(2000):
            console.write(0, "diagnostic\n")
        assert time.monotonic() - began < 0.2
        assert console.dropped_chunks > 0
        assert not console.close(timeout_s=0.02)
    finally:
        deadline = time.monotonic() + 2
        while not console.close(timeout_s=0.01) and time.monotonic() < deadline:
            drain(rfd)
        assert console.close()
        os.close(rfd)
        os.close(wfd)


def test_print_flush_and_existing_logging_handler_do_not_block_pause(monkeypatch):
    rfd, wfd = os.pipe()
    fill_pipe(wfd)
    stream = os.fdopen(wfd, "w", buffering=1)
    monkeypatch.setattr(sys, "stdout", stream)
    monkeypatch.setattr(sys, "stderr", stream)
    handler = logging.StreamHandler(stream)
    LOGGER.addHandler(handler)
    coordinator, left, right, _, _ = build()

    class Collision:
        def reason(self, **kwargs):
            return "test collision"

        def observe(self, states):
            pass

        def close(self):
            pass

    try:
        coordinator.connect()
        coordinator.enable()
        coordinator.collision = Collision()
        with queued_console() as output:
            began = time.monotonic()
            assert not coordinator.check_collision()
            for _ in range(100):
                print("STATUS", flush=True)
                coordinator.hold()
            assert time.monotonic() - began < 0.2
            assert coordinator.mode is TeleopMode.HOLDING
            assert len(left.holds) >= 100 and len(right.holds) >= 100
            assert not left.stopped and not right.stopped
        assert handler.stream is stream
    finally:
        LOGGER.removeHandler(handler)
        coordinator.close()
        deadline = time.monotonic() + 2
        while not output.close(timeout_s=0.01) and time.monotonic() < deadline:
            drain(rfd)
        stream.close()
        os.close(rfd)


def test_queue_drains_and_preserves_stdout_stderr_content():
    rfd, wfd = os.pipe()
    console = AsyncConsole(wfd, wfd)
    try:
        console.write(0, "状态正常\n")
        console.write(1, "warning\n")
        assert console.close()
        os.close(wfd)
        assert os.read(rfd, 65536).decode() == "状态正常\nwarning\n"
    finally:
        os.close(rfd)


def test_broken_output_does_not_raise_in_producer():
    rfd, wfd = os.pipe()
    os.close(rfd)
    console = AsyncConsole(wfd, wfd)
    try:
        console.write(1, "closed pipe")
        assert console.close()
        assert console.failed_streams == {1}
    finally:
        os.close(wfd)


def test_process_exits_even_with_writer_stuck_in_kernel(tmp_path):
    script = tmp_path / "blocked.py"
    script.write_text(
        "import os\nfrom dual_franka_gello.console_output import AsyncConsole\n"
        "r, w = os.pipe()\nos.set_blocking(w, False)\n"
        "try:\n while True: os.write(w, b'x'*4096)\n"
        "except BlockingIOError: pass\n"
        "os.set_blocking(w, True)\na = AsyncConsole(w, w)\n"
        "a.write(0, 'pending')\na.close(.02)\n"
    )
    result = subprocess.run(
        [sys.executable, str(script)],
        capture_output=True,
        timeout=5,
        env={**os.environ, "PYTHONPATH": str(PACKAGE / "python")},
    )
    assert result.returncode == 0, result.stderr.decode()
