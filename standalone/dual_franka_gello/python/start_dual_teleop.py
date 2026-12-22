#!/usr/bin/env python3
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

"""Start and supervise two arm daemons and the interactive GELLO coordinator."""

from __future__ import annotations

import argparse
import fcntl
import json
import math
import os
import shlex
import signal
import socket
import stat
import subprocess
import sys
import tempfile
import time
from contextlib import ExitStack
from pathlib import Path
from typing import Any

from dual_franka_gello.client import ArmClient, ArmTransportError
from dual_franka_gello.collision import CollisionConfig, CollisionProcess, select_cpus
from dual_franka_gello.coordinator import CoordinatorConfig
from dual_franka_gello.diagnostics import HostRecorder, KernelRecorder, network_routes
from dual_franka_gello.gello import GelloConfig
from dual_franka_gello.home import home_joints
from dual_franka_gello.session_timer import add_stop_after_argument
from run_dual_teleop import load_json
from set_fci_network_priority import check_priority, network_priority_session
from set_gello_usb_latency import ensure_usb_latency

PACKAGE = Path(__file__).resolve().parents[1]
REPO = PACKAGE.parents[1]
BINARY = REPO / "build/dual_franka_gello/dual_franka_arm_daemon"


def check_endpoint(path: str) -> None:
    """Reject occupied endpoints without deleting paths or stopping their owners."""
    fd = os.open(
        path + ".lock", os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW | os.O_CLOEXEC, 0o600
    )
    with os.fdopen(fd, "a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError(
                f"已有 daemon 占用 {path}；请在其终端正常退出后重试。"
            ) from exc
        try:
            mode = os.lstat(path).st_mode
        except FileNotFoundError:
            return
        if not stat.S_ISSOCK(mode):
            raise RuntimeError(f"socket 路径已被其他文件占用：{path}")
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as probe:
            probe.settimeout(0.2)
            try:
                probe.connect(path)
            except (ConnectionRefusedError, FileNotFoundError):
                # Only the daemon decides whether this stale path can be reclaimed.
                return
        raise RuntimeError(f"已有服务监听 {path}；请先正常退出该服务。")


def launch(
    arm_commands: dict[str, list[str]],
    coordinator_command: list[str],
    config: dict[str, Any],
    log_dir: Path,
    *,
    diagnostics: bool = True,
    trace_kernel: bool = False,
    collision_config: dict | None = None,
    collision_cpus: list[int] | None = None,
    collision_display_cpus: list[int] | None = None,
) -> int:
    """Own child processes, await fresh feedback, and clean up on every exit path."""
    timing = CoordinatorConfig(**config.get("coordinator", {}))
    timeout = float(config.get("startup_timeout_s", 10.0))
    if not 0 < timeout < float("inf"):
        raise ValueError("startup_timeout_s must be positive and finite")
    sockets = {side: config[side]["socket"] for side in arm_commands}
    if len(set(sockets.values())) != len(sockets):
        raise ValueError("左右臂必须使用不同的 socket")
    for endpoint in sockets.values():
        check_endpoint(endpoint)

    arm_commands = {side: list(command) for side, command in arm_commands.items()}
    if diagnostics:
        for side, command in arm_commands.items():
            # Only arm daemon commands accept callback tracing options.
            if Path(command[0]).name == BINARY.name:
                command.extend(["--timing-log", str(log_dir / f"{side}.timing.jsonl")])
    children: dict[str, subprocess.Popen] = {}
    host_recorder = None
    kernel_recorder = None
    collision_process = None
    interrupted = 0

    def on_signal(signum: int, frame: Any) -> None:
        nonlocal interrupted
        interrupted = signum

    handlers = {
        sig: signal.signal(sig, on_signal)
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)
    }
    result = 1
    with ExitStack() as stack:
        try:
            if collision_config is not None:
                collision_process = CollisionProcess(
                    collision_config,
                    collision_cpus or [],
                    log_dir,
                    collision_display_cpus,
                    cancelled=lambda: bool(interrupted),
                )
            if interrupted:
                return 128 + interrupted
            if diagnostics or trace_kernel:
                addresses = [
                    command[command.index("--robot") + 1]
                    for command in arm_commands.values()
                    if "--robot" in command and "--mock" not in command
                ]
                interfaces, routes = network_routes(addresses)
                if trace_kernel:
                    if not interfaces:
                        raise RuntimeError("未能确定 FCI 网卡，无法启动内核探针")
                    kernel_recorder = KernelRecorder(log_dir, interfaces)
                    kernel_recorder.start()
                    print(f"内核探针已开启：{log_dir}/kernel.trace", flush=True)
                    missing = kernel_recorder.metadata.get("unavailable", [])
                    if missing:
                        print(f"未提供的可选内核事件：{missing}", flush=True)
                if diagnostics:
                    host_recorder = HostRecorder(
                        log_dir / "host.jsonl", interfaces, routes
                    )
                    host_recorder.start()
                    print(
                        f"通信探针已开启：{log_dir}/{{left,right}}.timing.jsonl、host.jsonl",
                        flush=True,
                    )
            for side, command in arm_commands.items():
                log = stack.enter_context((log_dir / f"{side}.log").open("w"))
                children[side] = subprocess.Popen(
                    command,
                    stdin=subprocess.DEVNULL,
                    stdout=log,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                )
                if host_recorder is not None:
                    host_recorder.add_process(side, children[side].pid)
                print(
                    f"{side} daemon PID={children[side].pid} 日志：{log.name}",
                    flush=True,
                )
            clients = {side: ArmClient(endpoint) for side, endpoint in sockets.items()}
            deadline = time.monotonic() + timeout
            last: dict[str, Any] = {}
            while True:
                if interrupted:
                    return 128 + interrupted
                ready = []
                for side, client in clients.items():
                    code = children[side].poll()
                    if code is not None:
                        raise RuntimeError(f"{side} daemon 提前退出，退出码 {code}")
                    try:
                        state = client.state()
                    except ArmTransportError as exc:
                        last[side] = str(exc)
                        ready.append(False)
                        continue
                    last[side] = state
                    if (
                        state.get("fault_code", 0)
                        or state.get("stopping")
                        or state.get("stopped")
                    ):
                        raise RuntimeError(f"{side} daemon 故障：{state.get('fault')}")
                    if state.get("home_profile_version") != 1 or not state.get(
                        "home_open_supported"
                    ):
                        raise RuntimeError(f"{side} daemon 版本过旧，请重新编译")
                    ready.append(
                        bool(state.get("ready"))
                        and state.get("state_sequence", 0) > 0
                        and state.get("state_age_s", 1e9) < timing.state_max_age_s
                        and state.get("gripper_age_s", 1e9) < timing.gripper_max_age_s
                    )
                if all(ready):
                    break
                if time.monotonic() >= deadline:
                    raise TimeoutError(f"等待双臂就绪超时：{last}")
                time.sleep(0.05)

            print(
                "双臂已就绪，启动协调器。e=回位并张开夹爪；Enter=等待双 GELLO 各关节误差小于30°后接管；p/到时=暂停；q=回位张开后退出。",
                flush=True,
            )
            coordinator_fds = ()
            if collision_process is not None:
                fd = collision_process.socket.fileno()
                coordinator_command = [
                    *coordinator_command,
                    "--collision-fd",
                    str(fd),
                    "--collision-timeout-s",
                    str(collision_config["feedback_timeout_s"]),
                ]
                coordinator_fds = (fd,)
            children["coordinator"] = subprocess.Popen(
                coordinator_command, pass_fds=coordinator_fds
            )
            if host_recorder is not None:
                host_recorder.add_process("coordinator", children["coordinator"].pid)
            while not interrupted:
                code = children["coordinator"].poll()
                if code is not None:
                    result = code if code >= 0 else 128 - code
                    break
                # The coordinator also checks daemon faults through its existing protocol.
                exited = {side: children[side].poll() for side in arm_commands}
                if any(code is not None for code in exited.values()):
                    if kernel_recorder is not None:
                        kernel_recorder.freeze()
                    # q stops the daemons before the coordinator finishes cleanup.
                    try:
                        code = children["coordinator"].wait(timeout=1.0)
                    except subprocess.TimeoutExpired:
                        code = None
                    if code == 0 and all(
                        value in (None, 0) for value in exited.values()
                    ):
                        result = 0
                        break
                    raise RuntimeError(
                        f"daemon 提前退出：{exited}；协调器退出码：{code}"
                    )
                time.sleep(0.05)
            if interrupted:
                result = 128 + interrupted
        except (OSError, RuntimeError, ValueError) as exc:
            if interrupted:
                result = 128 + interrupted
            else:
                print(f"启动/运行失败：{exc}", file=sys.stderr, flush=True)
        finally:
            if kernel_recorder is not None:
                kernel_recorder.freeze()
            # Give the coordinator its normal finally/terminal restoration path.
            # Both owned daemons receive SIGTERM immediately, including on peer failure.
            for name, process in children.items():
                if process.poll() is None:
                    process.send_signal(
                        signal.SIGINT if name == "coordinator" else signal.SIGTERM
                    )
            deadline = time.monotonic() + 5.0
            for name, process in children.items():
                try:
                    process.wait(timeout=max(0.0, deadline - time.monotonic()))
                except subprocess.TimeoutExpired:
                    print(
                        f"{name} 未在 5 秒内退出，终止本次创建的 PID {process.pid}。",
                        file=sys.stderr,
                    )
                    process.kill()
                    process.wait()
            if collision_process is not None:
                collision_process.close()
            for recorder in (host_recorder, kernel_recorder):
                if recorder is not None:
                    try:
                        recorder.close()
                    except Exception as exc:
                        print(f"探针保存失败：{exc}", file=sys.stderr)
            if result != 0 and not interrupted:
                for side in arm_commands:
                    path = log_dir / f"{side}.log"
                    if path.exists():
                        print(
                            f"--- {side} 日志末尾 ---\n"
                            + "\n".join(
                                path.read_text(errors="replace").splitlines()[-15:]
                            ),
                            file=sys.stderr,
                        )
            for sig, handler in handlers.items():
                signal.signal(sig, handler)
            print(f"本次启动的进程已退出。日志保存在：{log_dir}", flush=True)
    return result


def positive_hand_speed(value: str) -> float:
    """Validate an explicit speed override before any process/device is opened."""
    try:
        speed = float(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(
            "Hand speed must be finite and positive (m/s)"
        ) from exc
    if not math.isfinite(speed) or speed <= 0:
        raise argparse.ArgumentTypeError("Hand speed must be finite and positive (m/s)")
    return speed


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config", type=Path, default=PACKAGE / "config/teleop.calibrated.json"
    )
    parser.add_argument(
        "--left-arm-config", type=Path, default=PACKAGE / "config/arm.left.json"
    )
    parser.add_argument(
        "--right-arm-config", type=Path, default=PACKAGE / "config/arm.right.json"
    )
    parser.add_argument("--left-ip", default="172.16.0.10")
    parser.add_argument("--right-ip", default="172.16.0.30")
    parser.add_argument(
        "--dry-run", action="store_true", help="只打印命令，不连接硬件或启动进程"
    )
    parser.add_argument(
        "--hand-speed",
        type=positive_hand_speed,
        metavar="M_PER_S",
        help="override both real Hands' move/grasp speed for this run; default: arm config",
    )
    parser.add_argument(
        "--trace-kernel",
        action="store_true",
        help="同时记录内核调度、IRQ/softirq、网卡事件；启动前需要 sudo 授权",
    )
    parser.add_argument(
        "--no-diagnostics",
        action="store_true",
        help="关闭新增逐周期和主机探针，用于开销对照",
    )
    parser.add_argument(
        "--collision-config", type=Path, default=PACKAGE / "config/collision.json"
    )
    parser.add_argument(
        "--collision-margin-mm",
        type=float,
        help="override geometric margin (default 45 mm)",
    )
    parser.add_argument(
        "--collision-headless",
        action="store_true",
        help="run collision checks without the viewer",
    )
    add_stop_after_argument(parser)
    args = parser.parse_args()
    try:
        config_path = args.config.resolve()
        config = load_json(config_path)
        collision = load_json(args.collision_config.resolve())
        if args.collision_margin_mm is not None:
            collision["security_margin_m"] = args.collision_margin_mm / 1000
        if args.collision_headless:
            collision["viewer"] = False
        collision = vars(CollisionConfig(**collision))
        control_cpus = []
        commands = {}
        for side in ("left", "right"):
            arm_path = getattr(args, f"{side}_arm_config").resolve()
            arm_config = load_json(arm_path)
            control_cpus.append(int(arm_config["realtime"]["control_cpu"]))
            home_joints(config[side]["arm_home"])
            leader = GelloConfig.from_mapping(config[side]["gello"])
            if not args.dry_run and not Path(leader.port).exists():
                raise RuntimeError(f"{side} GELLO 未连接：{leader.port}")
            commands[side] = [
                str(BINARY),
                "--config",
                str(arm_path),
                "--socket",
                config[side]["socket"],
                "--robot",
                getattr(args, f"{side}_ip"),
            ]
            if args.hand_speed is not None:
                commands[side].extend(["--hand-speed", str(args.hand_speed)])
        coordinator = [
            sys.executable,
            str(PACKAGE / "python/run_dual_teleop.py"),
            "--config",
            str(config_path),
        ]
        if args.stop_after_s is not None:
            coordinator.extend(["--stop-after-s", str(args.stop_after_s)])
        for name, command in {**commands, "coordinator": coordinator}.items():
            print(f"{name}: {shlex.join(command)}", flush=True)
        print(
            f"通信探针：{'关闭' if args.no_diagnostics else '开启'}；内核探针：{'开启（需要 sudo）' if args.trace_kernel else '关闭'}",
            flush=True,
        )
        print(
            f"MuJoCo: margin={collision['security_margin_m'] * 1000:g} mm, "
            f"event-driven, timeout={collision['feedback_timeout_s']} s, FIFO50, "
            f"viewer={collision['viewer']}; trigger=paired HOLD/pause",
            flush=True,
        )
        if args.dry_run:
            return 0
        if not os.access(BINARY, os.X_OK):
            raise RuntimeError(f"daemon 不存在或不可执行：{BINARY}；请先编译")
        for side in ("left", "right"):
            check_endpoint(config[side]["socket"])
        ensure_usb_latency(config)
        with network_priority_session([args.left_ip, args.right_ip]):
            network_cpus = []
            for address in (args.left_ip, args.right_ip):
                report = check_priority(address)
                if report.returncode != 0:
                    raise RuntimeError(
                        "FCI network discovery failed before collision CPU selection"
                    )
                network_cpus.extend(
                    int(irq["cpu"]) for irq in json.loads(report.stdout)["irqs"]
                )
            collision_cpus = select_cpus(control_cpus, network_cpus)
            collision_display_cpus = (
                select_cpus(control_cpus + collision_cpus, network_cpus)
                if collision["viewer"]
                else None
            )
            if args.trace_kernel:
                subprocess.run(["sudo", "-v"], check=True)
            log_dir = Path(tempfile.mkdtemp(prefix="dual-franka-gello-"))
            return launch(
                commands,
                coordinator,
                config,
                log_dir,
                diagnostics=not args.no_diagnostics,
                trace_kernel=args.trace_kernel,
                collision_config=collision,
                collision_cpus=collision_cpus,
                collision_display_cpus=collision_display_cpus,
            )
    except (
        OSError,
        RuntimeError,
        ValueError,
        KeyError,
        subprocess.SubprocessError,
    ) as exc:
        print(f"启动失败：{exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
