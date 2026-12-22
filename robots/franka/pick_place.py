# Copyright 2026 The RPent Authors. Apache-2.0.
"""通过现有 Native Env 和标定 RGB-D 执行受监督的 Franka 抓取放置。

需要已启动的 Native Env 和交互终端；脚本退出时停止控制桥并禁用运动。
"""

from __future__ import annotations

import argparse
import json
from collections.abc import Callable
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image

from robots.franka.env_client import FrankaEnvClient
from robots.franka.flash.replay import ask_human
from robots.franka.perception import back_project
from robots.franka.runtime_config import load_robot_config, set_robot_config_path
from robots.franka.tools import FrankaPrimitives, dump_state
from rpent.session import EnvState
from rpent.utils.logging import get_logger, init_output_dir
from rpent.utils.rpc.http_rpc import HttpRpcClient
from rpent.utils.rpc.rpc_client import RpcError

LOGGER = get_logger("franka_pick_place")
MAX_MOVE_M = 0.30
GRASP_HEIGHT_TOLERANCE_M = 0.003


def select_pink_pixel(image: np.ndarray, depth: np.ndarray) -> tuple[int, int]:
    """从腕部 RGB-D 中选择具有有效深度的粉红物体中心像素。"""
    rgb = np.asarray(image, dtype=float)
    depth = np.asarray(depth, dtype=float)
    if rgb.ndim != 3 or rgb.shape[-1] != 3 or depth.shape != rgb.shape[:2]:
        raise ValueError("腕部图像和深度必须具有匹配的 H×W 尺寸")
    red, green, blue = rgb[..., 0], rgb[..., 1], rgb[..., 2]
    mask = (
        (red > 90) & (red > 1.5 * green) & (blue > 1.15 * green) & (red > 1.15 * blue)
    )
    valid = mask & np.isfinite(depth) & (depth > 0.05) & (depth < 1.5)
    rows, cols = np.where(valid)
    if rows.size < 20:
        raise ValueError(f"粉红物体的有效深度像素不足：{rows.size}")
    center_row = float(np.median(rows))
    center_col = float(np.median(cols))
    valid_depth = depth[valid]
    median_depth = float(np.median(valid_depth))
    spread = max(
        float(np.percentile(valid_depth, 75) - np.percentile(valid_depth, 25)),
        0.005,
    )
    score = (rows - center_row) ** 2 + (cols - center_col) ** 2
    score += ((valid_depth - median_depth) / spread) ** 2
    selected = int(np.argmin(score))
    return int(rows[selected]), int(cols[selected])


def localize_object(
    env: FrankaEnvClient,
    output_dir: Path,
    *,
    pixel: tuple[int, int] | None,
) -> tuple[np.ndarray, dict[str, Any]]:
    """记录同一时刻的状态和 RGB-D，并把选定像素反投影到基坐标系。"""
    primitives = FrankaPrimitives(
        env=env,
        model=None,
        task_description="Localize the pick target without motion",
        check_cancelled=lambda: None,
    )
    state = EnvState(output_dir / "rgbd")
    dump_state(
        primitives,
        state,
        command=None,
        result=None,
        elapsed_s=None,
    )
    selected = pixel or select_pink_pixel(
        env.last_obs["wrist_images"], env.last_obs["wrist_depths"]
    )
    projection = back_project(
        row=selected[0],
        col=selected[1],
        camera="wrist",
        debug=True,
        state=state,
    ).data
    if "point_base" not in projection:
        raise RuntimeError(f"物体反投影失败：{projection}")
    point = np.asarray(projection["point_base"], dtype=float)
    if point.shape != (3,) or not np.isfinite(point).all():
        raise ValueError("反投影结果不是有限的 franka_base 三维坐标")
    return point, {"pixel_row_col": list(selected), "projection": projection}


def _pose(env: FrankaEnvClient) -> np.ndarray:
    return np.asarray(
        env.get_robot_state()["raw_base_state"]["tcp_pose"][:3], dtype=float
    )


def _width(env: FrankaEnvClient) -> float:
    state = env.get_robot_state()["raw_base_state"]["driver_state"]
    return float(state["gripper_width"])


def _capture(env: FrankaEnvClient, output_dir: Path, label: str) -> None:
    observation = env.get_observation()
    for key, suffix in (("main_images", "external"), ("wrist_images", "wrist")):
        Image.fromarray(np.asarray(observation[key])).save(
            output_dir / f"{label}_{suffix}.png"
        )
    np.savez(
        output_dir / f"{label}_depth.npz",
        main_depths=np.asarray(observation["main_depths"]),
        wrist_depths=np.asarray(observation["wrist_depths"]),
    )


def _move_to(
    env: FrankaEnvClient,
    target: np.ndarray,
    output_dir: Path,
    label: str,
) -> dict[str, Any]:
    current = _pose(env)
    delta = target - current
    distance = float(np.linalg.norm(delta))
    if distance > MAX_MOVE_M:
        raise ValueError(f"{label} 需要移动 {distance:.3f} m，超过 {MAX_MOVE_M:.2f} m")
    result = env.move_delta(delta)
    if not result.get("ok"):
        raise RuntimeError(f"{label} 未成功完成：{result}")
    _capture(env, output_dir, label)
    actual = _pose(env)
    return {
        "stage": label,
        "requested_delta": delta.tolist(),
        "actual_xyz": actual.tolist(),
        "target_error_m": float(np.linalg.norm(target - actual)),
    }


def _close_and_confirm(
    env: FrankaEnvClient,
    rpc: HttpRpcClient,
    output_dir: Path,
    confirm: Callable[[str, tuple[str, ...]], str],
    *,
    grip_width_range: tuple[float, float],
) -> dict[str, Any]:
    """处理物体接触造成的全闭保护，并在恢复运动前要求人工确认。"""
    contact_fault = None
    try:
        env.set_gripper(open=False)
        width = _width(env)
    except RpcError as exc:
        if (
            exc.method != "env.set_gripper"
            or "task made no measurable progress" not in str(exc)
        ):
            raise
        contact_fault = str(exc)
        control = rpc.call("env.control_status", timeout_s=3)
        if control.get("motion_enabled") is not False:
            raise RuntimeError("夹爪进度保护触发后运动仍处于启用状态") from exc
        feedback = (control.get("last_fault") or {}).get("feedback") or {}
        width = float(feedback.get("gripper_width", float("nan")))
    _capture(env, output_dir, "grasped")
    minimum, maximum = grip_width_range
    if not np.isfinite(width) or not minimum <= width <= maximum:
        raise RuntimeError(
            f"未检测到有效夹持：夹爪开度 {width!r} 不在 [{minimum}, {maximum}] 内；禁止提升"
        )
    answer = confirm(
        f"请查看 {output_dir / 'grasped_wrist.png'} 和外部画面。物体是否稳固位于两指之间？",
        ("grasped", "abort"),
    )
    if answer != "grasped":
        raise RuntimeError("操作员未确认夹持，停止任务")
    if contact_fault is not None:
        rpc.call("env.set_motion_enabled", kwargs={"enabled": True}, timeout_s=15)
        resumed_width = _width(env)
        if abs(resumed_width - width) > 0.005:
            raise RuntimeError(
                f"恢复运动后夹爪开度变化异常：{width} -> {resumed_width}"
            )
    return {
        "gripper_width_m": width,
        "contact_protection_recovered": contact_fault is not None,
        "operator_confirmed": True,
    }


def _stop(rpc: HttpRpcClient) -> dict[str, Any]:
    control = rpc.call("env.stop", timeout_s=5)
    return {
        "motion_enabled": control.get("motion_enabled"),
        "bridge_running": control.get("pi05_bridge", {}).get("running"),
        "command_thread_alive": control.get("pi05_bridge", {}).get(
            "command_thread_alive"
        ),
    }


def execute_pick_place(
    env: FrankaEnvClient,
    rpc: HttpRpcClient,
    object_xyz: np.ndarray,
    place_xyz: np.ndarray,
    output_dir: Path,
    *,
    confirm: Callable[[str, tuple[str, ...]], str] = ask_human,
    pregrasp_height_m: float = 0.08,
    lift_height_m: float = 0.10,
    descent_step_m: float = 0.02,
    place_tolerance_m: float = 0.015,
    grip_width_range: tuple[float, float] = (0.001, 0.080),
) -> dict[str, Any]:
    """执行一次抓取放置；成功或失败均停止本任务启用的控制桥。"""
    object_xyz = np.asarray(object_xyz, dtype=float)
    place_xyz = np.asarray(place_xyz, dtype=float)
    if object_xyz.shape != (3,) or place_xyz.shape != (3,):
        raise ValueError("抓取点和放置点必须是三维坐标")
    if not np.isfinite(object_xyz).all() or not np.isfinite(place_xyz).all():
        raise ValueError("抓取点和放置点必须有限")
    if pregrasp_height_m <= 0.02 or lift_height_m <= 0.02:
        raise ValueError("预抓取高度和提升高度必须大于 0.02 m")
    if not 0 < descent_step_m <= 0.02 or place_tolerance_m <= 0:
        raise ValueError("下降步长必须位于 (0, 0.02] m，放置容差必须为正")
    if not 0 <= grip_width_range[0] < grip_width_range[1] <= 0.085:
        raise ValueError("有效夹持开度范围必须位于 [0, 0.085] m 内")
    control = rpc.call("env.control_status", timeout_s=3)
    if (
        control.get("motion_enabled")
        or control.get("busy")
        or control.get("stream_owner")
    ):
        raise RuntimeError("Native Env 已被其他运动任务占用；请先正常结束该任务")

    output_dir.mkdir(parents=True, exist_ok=True)
    events: list[dict[str, Any]] = []
    try:
        answer = confirm(
            "请确认工作区与路径净空、负载和夹爪配置已核验、操作员已守在急停旁。",
            ("ready", "abort"),
        )
        if answer != "ready":
            raise RuntimeError("操作员在运动前终止任务")
        rpc.call("env.set_motion_enabled", kwargs={"enabled": True}, timeout_s=15)
        env.set_gripper(open=True)
        pregrasp = object_xyz + np.array([0.0, 0.0, pregrasp_height_m])
        events.append(_move_to(env, pregrasp, output_dir, "pregrasp"))

        for index in range(20):
            remaining = float(_pose(env)[2] - object_xyz[2])
            if abs(remaining) <= GRASP_HEIGHT_TOLERANCE_M:
                break
            if remaining < 0:
                raise RuntimeError("实际 TCP 已低于抓取高度，停止下降")
            result = env.move_delta([0.0, 0.0, -min(descent_step_m, remaining)])
            if not result.get("ok"):
                raise RuntimeError(f"下降失败：{result}")
            _capture(env, output_dir, f"descend_{index:02d}")
        else:
            raise RuntimeError("未能在 20 个受限下降步内到达抓取高度")
        events.append(
            _close_and_confirm(
                env,
                rpc,
                output_dir,
                confirm,
                grip_width_range=grip_width_range,
            )
        )

        current = _pose(env)
        trial_lift = current.copy()
        trial_lift[2] = object_xyz[2] + 0.02
        events.append(_move_to(env, trial_lift, output_dir, "lift_check"))
        if (
            confirm(
                "请检查双相机画面：物体是否随夹爪离开台面并保持稳定？",
                ("lifted", "abort"),
            )
            != "lifted"
        ):
            raise RuntimeError("操作员未确认提升成功")
        transport = current.copy()
        transport[2] = object_xyz[2] + lift_height_m
        events.append(_move_to(env, transport, output_dir, "transport_lift"))

        placement = _move_to(env, place_xyz, output_dir, "place_target")
        events.append(placement)
        if placement["target_error_m"] > place_tolerance_m:
            raise RuntimeError(
                f"放置位置误差 {placement['target_error_m']:.4f} m 超过容差；禁止释放"
            )
        env.set_gripper(open=True)
        _capture(env, output_dir, "released")
        if (
            confirm(
                "请检查双相机画面：物体是否已释放到目标区域且夹爪已松开物体？",
                ("released", "abort"),
            )
            != "released"
        ):
            raise RuntimeError("操作员未确认释放成功")
        report: dict[str, Any] = {
            "ok": True,
            "object_xyz": object_xyz.tolist(),
            "place_xyz": place_xyz.tolist(),
            "events": events,
        }
    except BaseException as exc:
        try:
            _stop(rpc)
        except Exception as stop_exc:
            raise RuntimeError(
                f"任务失败：{exc}；此外停止运动失败：{stop_exc}"
            ) from exc
        raise
    report["final_control"] = _stop(rpc)
    return report


def main() -> None:
    """连接现有 Native Env，定位目标并执行受监督的抓取放置。"""
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.ArgumentDefaultsHelpFormatter
    )
    parser.add_argument("--env-endpoint", default="http://127.0.0.1:8770")
    parser.add_argument("--robot-ip", required=True)
    parser.add_argument("--robot-config", type=Path, required=True)
    parser.add_argument(
        "--place-xyz",
        type=float,
        nargs=3,
        required=True,
        help="放置 TCP 的 franka_base 坐标，单位 m",
    )
    parser.add_argument(
        "--object-pixel",
        type=int,
        nargs=2,
        metavar=("ROW", "COL"),
        help="腕部图像中的目标像素；省略时自动分割粉红物体",
    )
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--pregrasp-height-m", type=float, default=0.08)
    parser.add_argument("--lift-height-m", type=float, default=0.10)
    parser.add_argument("--descent-step-m", type=float, default=0.02)
    parser.add_argument("--place-tolerance-m", type=float, default=0.015)
    parser.add_argument(
        "--grip-width-range-m",
        type=float,
        nargs=2,
        default=(0.001, 0.080),
        help="允许提升的夹持开度范围，单位 m",
    )
    args = parser.parse_args()

    output_dir = init_output_dir(args.output_dir)
    config = load_robot_config(args.robot_config, robot_ip=args.robot_ip)
    if config["robot"].get("backend") != "pi05_droid":
        raise ValueError("此脚本要求 robot.backend: pi05_droid")
    set_robot_config_path(args.robot_config)
    rpc = HttpRpcClient(args.env_endpoint)
    env = FrankaEnvClient(rpc, reset_on_connect=False, disarm_on_close=False)
    if (
        env.meta.get("robot_ip") != args.robot_ip
        or env.meta.get("backend") != "pi05_droid"
    ):
        raise ValueError("Native Env 的机器人 IP 或后端与请求不匹配")

    object_xyz, localization = localize_object(
        env,
        output_dir,
        pixel=tuple(args.object_pixel) if args.object_pixel is not None else None,
    )
    LOGGER.info("抓取点 franka_base：%s", object_xyz.tolist())
    report = execute_pick_place(
        env,
        rpc,
        object_xyz,
        np.asarray(args.place_xyz),
        output_dir,
        pregrasp_height_m=args.pregrasp_height_m,
        lift_height_m=args.lift_height_m,
        descent_step_m=args.descent_step_m,
        place_tolerance_m=args.place_tolerance_m,
        grip_width_range=tuple(args.grip_width_range_m),
    )
    report["localization"] = localization
    report_path = output_dir / "result.json"
    report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n")
    LOGGER.info("抓取放置完成；报告：%s", report_path)


if __name__ == "__main__":
    main()
