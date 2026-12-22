#!/usr/bin/env python3
# Copyright 2026 The RPent Authors.
# SPDX-License-Identifier: Apache-2.0
"""Check/set both configured GELLO FTDI latency timers without opening serial ports."""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path

SIDES = ("left", "right")
DEFAULT_CONFIG = Path(__file__).resolve().parents[1] / "config/teleop.calibrated.json"


@dataclass(frozen=True)
class UsbDevice:
    """Resolved GELLO identity and its original buffering setting."""

    side: str
    port: Path
    device: Path
    attribute: Path
    latency_ms: int


def discover(
    ports: dict[str, str],
    *,
    dev_root: Path = Path("/dev"),
    sys_root: Path = Path("/sys/bus/usb-serial/devices"),
) -> list[UsbDevice]:
    """Resolve both ports and validate their FTDI attributes before any writes."""
    devices = []
    for side in SIDES:
        port = Path(ports[side])
        device = port.resolve(strict=True)
        if device.parent != dev_root or not re.fullmatch(r"ttyUSB[0-9]+", device.name):
            raise RuntimeError(
                f"{side} GELLO 不是预期的 ttyUSB 设备：{port} -> {device}"
            )
        attribute = sys_root / device.name / "latency_timer"
        try:
            latency = int(attribute.read_text().strip())
        except (OSError, ValueError) as exc:
            raise RuntimeError(f"无法读取 {side} GELLO FTDI 延迟：{attribute}") from exc
        devices.append(UsbDevice(side, port, device, attribute, latency))
    if devices[0].device == devices[1].device:
        raise RuntimeError("左右 GELLO 配置指向同一个 USB 设备")
    return devices


def show(devices: list[UsbDevice]) -> None:
    """Report the identities and current latency values for both leaders."""
    for device in devices:
        print(
            f"{device.side} GELLO: {device.port} -> {device.device.name}, "
            f"USB latency={device.latency_ms} ms",
            flush=True,
        )


def apply_latency(devices: list[UsbDevice]) -> None:
    """Apply 1 ms to both devices; restore changed values if either write fails."""
    changed = []
    try:
        for device in devices:
            if device.port.resolve(strict=True) != device.device:
                raise RuntimeError(f"{device.side} GELLO 设备映射发生变化，请重新启动")
            if device.latency_ms == 1:
                continue
            changed.append(device)
            device.attribute.write_text("1\n")
            if int(device.attribute.read_text()) != 1:
                raise RuntimeError(f"{device.side} GELLO USB 延迟写入后复查失败")
    except BaseException as exc:
        errors = []
        for device in reversed(changed):
            try:
                if device.port.resolve(strict=True) != device.device:
                    raise RuntimeError(f"{device.side} GELLO 设备映射已改变")
                device.attribute.write_text(f"{device.latency_ms}\n")
            except (OSError, RuntimeError) as rollback_error:
                errors.append(str(rollback_error))
        if errors:
            raise RuntimeError(
                "USB 延迟设置失败，恢复原值也失败：" + "; ".join(errors)
            ) from exc
        raise


def ensure_usb_latency(config: dict) -> None:
    """Check both leaders, use sudo only if needed, and verify before startup."""
    ports = {side: config[side]["gello"]["port"] for side in SIDES}
    devices = discover(ports)
    show(devices)
    if any(device.latency_ms != 1 for device in devices):
        print(
            "需要将双 GELLO USB 延迟设为 1 ms；sudo 可能要求输入密码。"
            "此时尚未启动本次机械臂控制或打开 GELLO 串口。",
            flush=True,
        )
        command = [
            "/usr/bin/python3",
            "-I",
            str(Path(__file__).resolve()),
            "--apply",
            "--left-port",
            str(devices[0].port.absolute()),
            "--right-port",
            str(devices[1].port.absolute()),
        ]
        if os.geteuid() != 0:
            command.insert(0, "sudo")
        try:
            subprocess.run(command, check=True)
        except (OSError, subprocess.CalledProcessError) as exc:
            raise RuntimeError("USB 延迟设置未成功，本次启动已取消") from exc
        verified = discover(ports)
        if any(
            before.device != after.device for before, after in zip(devices, verified)
        ):
            raise RuntimeError("USB 设备映射在设置期间变化，本次启动已取消")
        devices = verified
        show(devices)
    if any(device.latency_ms != 1 for device in devices):
        raise RuntimeError("双 GELLO USB 延迟复查未达到 1 ms，本次启动已取消")
    print("双 GELLO USB 延迟检查通过：left=1 ms，right=1 ms", flush=True)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--left-port")
    parser.add_argument("--right-port")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--check", action="store_true", help="只检查；未达 1 ms 返回 1")
    mode.add_argument("--apply", action="store_true", help="通过 sudo 设置为 1 ms")
    args = parser.parse_args()
    try:
        config = (
            json.loads(args.config.read_text())
            if args.left_port is None or args.right_port is None
            else {}
        )
        ports = {
            side: getattr(args, f"{side}_port") or config[side]["gello"]["port"]
            for side in SIDES
        }
        devices = discover(ports)
        show(devices)
        if args.apply:
            if os.geteuid() != 0:
                raise RuntimeError("--apply 需要 sudo；--check 不需要管理员权限")
            apply_latency(devices)
            devices = discover(ports)
            show(devices)
        return int(any(device.latency_ms != 1 for device in devices))
    except (OSError, RuntimeError, ValueError, KeyError, TypeError) as exc:
        print(f"GELLO USB 延迟检查/设置失败：{exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
