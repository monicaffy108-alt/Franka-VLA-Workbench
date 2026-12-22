# Copyright 2026 The RPent Authors.
# SPDX-License-Identifier: Apache-2.0
"""Prepare OS receive scheduling without starting RPent, ROS, or any bridge."""

from __future__ import annotations

import fcntl
import json
import os
import shlex
import stat
import subprocess
from contextlib import contextmanager
from pathlib import Path
from typing import Iterator

REPO = Path(__file__).resolve().parents[3]
HELPER = REPO / "robots/franka/fix_fci_network_priority.py"
LOCK = Path("/run/lock/rpent-fci-network.lock")


def helper_command(address: str, mode: str) -> list[str]:
    return [
        "/usr/bin/python3",
        str(HELPER),
        "--local-discovery",
        "--robot-ip",
        address,
        mode,
    ]


def check_priority(address: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        helper_command(address, "--check"), capture_output=True, text=True, timeout=10
    )


@contextmanager
def network_priority_session(addresses: list[str]) -> Iterator[None]:
    """Prepare FIFO99 before launch, then exclude administrative scheduler edits.

    Reuse the existing OS-only helper's identity checks, backup and rollback.
    Both addresses are checked even when they use one NIC. Once that NIC is
    prepared, the second check does not repeat sudo or rewrite its priority.
    """
    for address in dict.fromkeys(addresses):
        checked = check_priority(address)
        if checked.returncode != 0 or not LOCK.exists():
            command = ["sudo", *helper_command(address, "--apply")]
            print(f"准备 FCI 接收线程 FIFO99：{shlex.join(command)}", flush=True)
            subprocess.run(command, check=True)
            checked = check_priority(address)
        if checked.returncode != 0:
            raise RuntimeError(
                f"FCI 网卡实时调度校验失败 ({address})：{checked.stderr.strip()}"
            )
    fd = os.open(LOCK, os.O_RDONLY | os.O_NOFOLLOW | os.O_CLOEXEC | os.O_NONBLOCK)
    try:
        info = os.fstat(fd)
        if (
            not stat.S_ISREG(info.st_mode)
            or info.st_uid != 0
            or info.st_nlink != 1
            or info.st_mode & 0o022
        ):
            raise RuntimeError("FCI network lock has unsafe ownership or permissions")
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError("已有机器人控制或网卡配置操作占用 FCI 调度锁") from exc
        # Recheck under the lock, closing the setup-to-launch race.
        for address in dict.fromkeys(addresses):
            checked = check_priority(address)
            if checked.returncode != 0:
                raise RuntimeError(
                    f"FCI 网卡配置在启动前发生变化：{checked.stderr.strip()}"
                )
            state = json.loads(checked.stdout)
            threads = ", ".join(
                f"{t['name']} TID={t['tid']} FIFO={t['priority']}"
                for t in state["threads"]
            )
            print(
                f"FCI 网卡已验证 {address} → {state['interface']}：{threads}",
                flush=True,
            )
        yield
    finally:
        os.close(fd)
