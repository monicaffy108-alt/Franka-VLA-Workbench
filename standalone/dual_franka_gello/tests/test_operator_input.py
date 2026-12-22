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

from __future__ import annotations

import os
import queue
import sys
import termios
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))

from run_dual_teleop import operator_input  # noqa: E402


def test_operator_input_accepts_single_keys_without_enter(monkeypatch) -> None:
    master_fd, slave_fd = os.openpty()
    stream = os.fdopen(slave_fd, "r", encoding="utf-8")
    original = termios.tcgetattr(slave_fd)
    commands: queue.SimpleQueue[str] = queue.SimpleQueue()
    stop = threading.Event()
    monkeypatch.setattr(sys, "stdin", stream)
    thread = threading.Thread(target=operator_input, args=(commands, stop))
    try:
        thread.start()
        deadline = time.monotonic() + 1.0
        while termios.tcgetattr(slave_fd)[3] & termios.ICANON:
            if time.monotonic() >= deadline:
                raise TimeoutError("operator input did not enter cbreak mode")
            time.sleep(0.005)
        os.write(master_fd, b"xSe\rP\nHq\n")
        deadline = time.monotonic() + 1.0
        while commands.qsize() < 8 and time.monotonic() < deadline:
            time.sleep(0.005)
        # q may be refused by collision monitoring; input must remain available.
        assert thread.is_alive()
        stop.set()
        thread.join(timeout=1.0)
        assert not thread.is_alive()
        assert [commands.get_nowait() for _ in range(8)] == [
            "s",
            "e",
            "\n",
            "p",
            "\n",
            "h",
            "q",
            "\n",
        ]
        assert termios.tcgetattr(slave_fd) == original
    finally:
        stop.set()
        thread.join(timeout=1.0)
        stream.close()
        os.close(master_fd)
