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
"""Check/initialize Robotiq through its exclusive helper, without closing to a target."""

from __future__ import annotations

import argparse
import json
import logging
import signal
import time
from pathlib import Path

from gripper_hold import (
    DEFAULT_PROFILE,
    DEFAULT_TOOL,
    ROOT,
    ToolConnection,
    load_settings,
    ready,
)

LOGGER = logging.getLogger(__name__)


def initialize_gripper(
    tool: Path, profile: Path, log: Path, timeout_s: float = 12
) -> dict:
    """Activate once if inactive, preserve ready grippers, never clear hardware faults.

    Activation is a real motor operation even without a position target. The
    helper owns a 250 ms heartbeat watchdog and cancels unfinished initialization
    on disconnect. Only an idle 0x09 flag is polled without writes before checks.
    """
    settings = load_settings(profile)
    connection = ToolConnection(tool, settings["device"], log)
    activation_requested = False
    complete = False
    try:
        status = connection.request({"op": "status"})
        communication_deadline = time.monotonic() + 2
        while status.get("fault") == 9 and time.monotonic() < communication_deadline:
            time.sleep(0.05)
            status = connection.request({"op": "status"})
        initial = dict(status)
        if status.get("fault") != 0:
            raise ValueError(f"夹爪故障 gFLT={status.get('fault')}，不自动清除或复位")
        if status.get("activated") and status.get("status") == 3:
            ready(status)
            complete = True
            return {
                "state": "already_ready",
                "activated_now": False,
                "initial": initial,
                "feedback": status,
                "message": "夹爪已激活且就绪；未发送激活或开合命令",
            }
        if status.get("status") not in (0, 1):
            raise ValueError(f"不支持的夹爪状态 gSTA={status.get('status')}，拒绝复位")
        if status["status"] == 0:
            LOGGER.warning("夹爪未就绪：正在自动激活，可能产生手指动作；未发送闭合目标")
            activation_requested = True
            status = connection.request({"op": "activate"})
        else:
            LOGGER.warning("夹爪正在初始化，仅读取等待，不重置其激活过程")
        deadline = time.monotonic() + timeout_s
        while True:
            if (
                status.get("activated")
                and status.get("status") == 3
                and status.get("fault") == 0
                and not status.get("activation_pending", False)
            ):
                ready(status)
                complete = True
                return {
                    "state": "activated" if activation_requested else "waited_ready",
                    "activated_now": activation_requested,
                    "initial": initial,
                    "feedback": status,
                    "message": "夹爪激活完成，gSTA=3 / gFLT=0；尚未闭合保持",
                }
            if status.get("fault") not in (0, 5, 7) or status.get("status") not in (
                0,
                1,
                3,
            ):
                raise ValueError(
                    f"激活异常：gSTA={status.get('status')}, gFLT={status.get('fault')}；不自动重试"
                )
            if time.monotonic() >= deadline:
                raise TimeoutError("等待夹爪激活完成超时；不自动重试")
            time.sleep(0.05)
            status = connection.request({"op": "status"})
    finally:
        try:
            if activation_requested and not complete:
                try:
                    stopped = connection.request({"op": "stop"})
                    if stopped.get("activation_pending") or stopped.get(
                        "goto_requested"
                    ):
                        raise ValueError("夹爪激活取消／STOP 未确认")
                except Exception as error:
                    LOGGER.error("激活取消未确认，请现场检查：%s", error)
                    raise RuntimeError(
                        f"激活失败且取消／STOP 未确认，请现场检查：{error}"
                    ) from error
        finally:
            connection.close()


def startup_check(
    enabled: bool, demo: bool, tool: Path, profile: Path, log: Path
) -> dict:
    """Keep opt-out and synthetic startup strictly free of device access."""
    if demo or not enabled:
        return {
            "state": "skipped",
            "activated_now": False,
            "message": "模拟模式跳过真实夹爪" if demo else "已禁用启动自动激活",
        }
    log.parent.mkdir(parents=True, exist_ok=True)
    try:
        result = initialize_gripper(tool, profile, log)
    except Exception as error:
        result = {
            "state": "failed",
            "activated_now": False,
            "error": str(error),
            "message": "夹爪启动检查／激活失败（不自动重试）：" + str(error),
        }
    result["log_path"] = str(log)
    return result


def main() -> None:
    """Execute one explicitly requested activation, preserving a ready gripper."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tool", type=Path, default=DEFAULT_TOOL)
    parser.add_argument("--profile", type=Path, default=DEFAULT_PROFILE)
    parser.add_argument(
        "--log", type=Path, default=ROOT / "logs/calibration_gripper_activation.log"
    )
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO)

    def interrupt(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    args.log.parent.mkdir(parents=True, exist_ok=True)
    try:
        print(
            json.dumps(
                initialize_gripper(args.tool, args.profile, args.log),
                indent=2,
                ensure_ascii=False,
            )
        )
    except KeyboardInterrupt:
        parser.exit(130, "激活已中断；请检查夹爪状态\n")
    except Exception as error:
        parser.exit(2, f"激活失败：{error}\n")


if __name__ == "__main__":
    main()
