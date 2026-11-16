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
"""Local browser workbench for fixed-board touch calibration; motion is opt-in."""

from __future__ import annotations

import argparse
import base64
import copy
import hashlib
import json
import logging
import secrets
import signal
import threading
import time
import urllib.parse
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from zoneinfo import ZoneInfo

import cv2
import numpy as np
from activate_gripper import startup_check
from base_handeye_collect import CaptureConfig, Collector
from camera_service_startup import CameraServiceStartup
from common import check_camera, stats, write_json
from fixed_board_touch import (
    DEFAULT_TIP,
    FIT_CORNERS,
    TOUCH_THRESHOLD_COMPARISON,
    TOUCH_THRESHOLDS_MM,
    VALIDATION_CORNERS,
    atomic_json,
    capture_touch,
    corner_point,
    load_tip,
    locked_session,
    refit_snapshot,
    snapshot_from_camera,
    solve_session,
    tip_position,
)
from gripper_hold import DEFAULT_PROFILE, DEFAULT_TOOL, GripperHold, load_settings

LOGGER = logging.getLogger(__name__)
HERE = Path(__file__).resolve().parent
PLAN = [
    {"corner": list(c), "role": role}
    for role, points in (("fit", FIT_CORNERS), ("validation", VALIDATION_CORNERS))
    for c in points
]
EXPECTED_COUNTS = {
    "fit": len(FIT_CORNERS),
    "validation": len(VALIDATION_CORNERS),
}


class Hardware:
    """Reuse the established camera, arm reader and exclusive gripper owner."""

    def __init__(self, tool: Path, profile: Path):
        self.tool, self.profile = tool, profile

    def camera(self, config: CaptureConfig) -> dict:
        """Read one raw camera frame with a bounded network timeout."""
        with urllib.request.urlopen(config.camera_url, timeout=3) as response:
            return json.load(response)

    def hold(self, root: Path):
        """Construct a gripper guard; construction itself sends no command."""
        return GripperHold(self.tool, load_settings(self.profile), root)

    def touch(self, data: dict, item: dict, root: Path) -> dict:
        """Acquire a manual stationary contact, not a motion target."""
        return capture_touch(data, tuple(item["corner"]), item["role"], root)

    def preflight(self, data: dict, root: Path) -> dict:
        """Read actual arm state and verify the configured tip's EE contract."""
        state = Collector(CaptureConfig(**data["config"]), root).read_state()
        point = tip_position(state, data["tip"])
        return {
            "robot_mode": state["robot_mode"],
            "has_errors": state["has_errors"],
            "point_base_m": point.tolist(),
            "checked_at_s": time.time(),
        }


class DemoHold:
    """No-device guard for browser development; never starts the SDK helper."""

    settings = {"position": 227, "speed": 64, "force": 64, "device": "SIMULATION"}

    def __init__(self):
        self.stopped = False

    def __enter__(self):
        return self

    def request_stop(self):
        self.stopped = True

    def check(self):
        if self.stopped:
            raise ValueError("模拟保持已停止")
        return {
            "activated": True,
            "goto_requested": True,
            "status": 3,
            "object_detection": 3,
            "fault": 0,
            "requested_position": 227,
            "position": 227,
            "host_time_s": time.time(),
            "host_monotonic_s": time.monotonic(),
            "target_position": 227,
        }

    def __exit__(self, *args):
        self.stopped = True


class DemoHardware(Hardware):
    """Synthetic image and poses; no real camera/robot/gripper calls in demo mode."""

    def __init__(self):
        self.base_board = np.eye(4)
        self.base_board[:3, 3] = [0.4, -0.12, 0.15]
        board = np.zeros((440, 320), np.uint8)
        for y in range(11):
            for x in range(8):
                if (x + y) % 2 == 0:
                    board[y * 40 : (y + 1) * 40, x * 40 : (x + 1) * 40] = 255
        image = cv2.copyMakeBorder(
            board, 80, 80, 80, 80, cv2.BORDER_CONSTANT, value=160
        )
        self.png = base64.b64encode(cv2.imencode(".png", image)[1]).decode()

    def camera(self, config):
        return {
            "serial": config.camera_serial,
            "width": 480,
            "height": 600,
            "K": [[800.0, 0, 240.0], [0, 800.0, 300.0], [0, 0, 1]],
            "distortion": [0.0] * 5,
            "distortion_model": "distortion.brown_conrady",
            "png_b64": self.png,
            "host_received_s": time.time(),
        }

    def hold(self, root):
        return DemoHold()

    def touch(self, data, item, root):
        config = CaptureConfig(**data["config"])
        obj = corner_point(tuple(item["corner"]), config, data["board"])
        point = obj + self.base_board[:3, 3]
        ee = np.eye(4)
        ee[:3, 3] = point - np.asarray(data["tip"]["p_ee_tip_m"])
        state = {
            "O_T_EE": ee.flatten(order="F").tolist(),
            "F_T_EE": np.array(data["tip"]["F_T_EE"]).flatten(order="F").tolist(),
            "dq": [0.0] * 7,
            "robot_mode": 1,
            "has_errors": False,
        }
        return {
            "index": len(data["touches"]) + 1,
            "corner": item["corner"],
            "role": item["role"],
            "point_board_m": obj.tolist(),
            "point_base_m": point.tolist(),
            "before": state,
            "after": copy.deepcopy(state),
            "captured_at_s": time.time(),
            "excluded": False,
            "simulation": True,
        }

    def preflight(self, data, root):
        return {
            "robot_mode": 1,
            "has_errors": False,
            "simulation": True,
            "checked_at_s": time.time(),
        }


def token_equal(a: str | None, b: str | None) -> bool:
    """Compare authentication values without accepting absent tokens."""
    return bool(a and b and secrets.compare_digest(a, b))


class Workbench:
    """Single-session controller with independent lease, gripper and camera workers."""

    def __init__(
        self,
        sessions: Path,
        config: CaptureConfig,
        hardware: Hardware,
        session: Path | None = None,
        demo: bool = False,
        lease_s: float = 4,
    ):
        self.sessions, self.config, self.hardware, self.demo = (
            sessions.resolve(),
            config,
            hardware,
            demo,
        )
        self.sessions.mkdir(parents=True, exist_ok=True)
        self.mu = threading.RLock()
        self.executor = ThreadPoolExecutor(
            max_workers=1, thread_name_prefix="touch-operation"
        )
        self.closed = threading.Event()
        self.root = None
        self.data = None
        self.file_lock = None
        self.owner = None
        self.lease_s, self.heartbeat_at = lease_s, 0.0
        self.epoch = 0
        self.hold = None
        self.hold_thread = None
        self.hold_phase = "stopped"
        self.hold_feedback = None
        self.stop_error = None
        self.queue = []
        self.busy = None
        self.job = None
        self.result = None
        self.result_hash = None
        self.result_file = None
        self.arm_status = None
        self.gripper_startup = None
        self.message = "请检查配置并锁定棋盘参考。打开网页不会执行硬件动作。"
        self.events = []
        self.request_ids = {}
        self.jpeg = None
        self.frame_at = 0.0
        self.camera_status = {"ok": False, "error": "等待相机画面"}
        self.analysis = {"state": "waiting", "message": "等待完整棋盘检测"}
        self.detected_jpeg = None
        self.detected_at = 0.0
        if session:
            self._load(session.resolve())
        self.watchdog = threading.Thread(target=self._watch, daemon=True)
        self.preview_thread = threading.Thread(target=self._preview, daemon=True)
        self.analysis_thread = threading.Thread(target=self._analyze, daemon=True)

    def start_workers(self) -> None:
        """Start read-only previews and lease checks, never gripper closure."""
        self.watchdog.start()
        self.preview_thread.start()
        self.analysis_thread.start()

    def _event(self, message: str):
        self.message = message
        self.events.append({"time": time.time(), "message": message})
        self.events = self.events[-60:]

    def _save(self):
        try:
            atomic_json(self.root / "session.json", self.data)
        except Exception:
            # A failed disk write must not leave the UI claiming an unsaved touch.
            self.data = json.loads((self.root / "session.json").read_text())
            raise

    def _load(self, root: Path):
        if self.root == root:
            self._event("当前会话已载入；未重新初始化或启动夹爪。")
            return
        if self.demo and root.parent != self.sessions:
            raise ValueError("模拟模式不能导入真实会话")
        lock = locked_session(root)
        data = lock.__enter__()
        try:
            if bool(data.get("simulation", False)) != self.demo:
                raise ValueError("模拟与实机会话禁止混用")
            if data.get("archived_at_s"):
                raise ValueError("会话已归档，请先在网页恢复")
            CaptureConfig(**data["config"])
            load_tip(data["tip"])
        except BaseException:
            lock.__exit__(None, None, None)
            raise
        if self.file_lock:
            self.file_lock.__exit__(None, None, None)
        self.file_lock, self.root, self.data = lock, root, data
        self.config = CaptureConfig(**data["config"])
        self.queue = []
        self.result = self.result_hash = self.result_file = None
        for path in sorted(
            root.glob("touch_result*.json"),
            key=lambda p: p.stat().st_mtime,
            reverse=True,
        ):
            try:
                result = json.loads(path.read_text())
                if result.get("schema") == "rpent.fixed_board_touch_result.v1":
                    self.result, self.result_hash, self.result_file = (
                        result,
                        result.get("source_session_sha256"),
                        path.name,
                    )
                    break
            except (OSError, ValueError):
                continue
        self._event("已载入已有会话；夹爪未启动。请确认现场仍与参考图一致。")

    def _active(self):
        return (
            [s for s in self.data["touches"] if not s.get("excluded")]
            if self.data
            else []
        )

    def _missing(self):
        active = {tuple(s["corner"]): s["role"] for s in self._active()}
        return [copy.deepcopy(i) for i in PLAN if tuple(i["corner"]) not in active]

    def claim(self) -> str:
        """Grant one tab an expiring control capability; other tabs remain viewers."""
        with self.mu:
            if self.owner or self.hold_phase in ("starting", "holding", "stopping"):
                raise ValueError("已有操作页面，或夹爪尚未停止；本页面只读")
            if self.hold or (self.hold_thread and self.hold_thread.is_alive()):
                raise ValueError("夹爪控制线程尚未退出，暂不能取得操作权")
            # A latched hardware fault still blocks start, but must not block
            # offline session management once the owner thread has exited.
            self.owner = secrets.token_urlsafe(24)
            self.heartbeat_at = time.monotonic()
            return self.owner

    def heartbeat(self, lease: str):
        with self.mu:
            if not token_equal(lease, self.owner):
                raise PermissionError("控制权已失效")
            self.heartbeat_at = time.monotonic()

    def _authorized(self, lease):
        if (
            not token_equal(lease, self.owner)
            or time.monotonic() - self.heartbeat_at > self.lease_s
        ):
            raise PermissionError("控制权已失效，请重新取得控制权")

    def stop(self, message="已请求停止采集；不会发送张开命令", release=False):
        """Interrupt independently of slow arm reads or vision operations."""
        with self.mu:
            self.epoch += 1
            if release:
                self.owner = None
            if self.hold:
                self.hold.request_stop()
                self.hold_phase = "stopping"
            elif self.hold_phase != "stop_failed":
                self.hold_phase = "stopped"
            self._event(message)

    def _watch(self):
        while not self.closed.wait(0.1):
            with self.mu:
                expired = (
                    self.owner and time.monotonic() - self.heartbeat_at > self.lease_s
                )
            if expired:
                self.stop("控制页面心跳超时：已请求停止，禁止自动恢复", release=True)

    def _run_hold(self, guard, epoch):
        error = None
        try:
            with guard:
                with self.mu:
                    if epoch != self.epoch:
                        guard.request_stop()
                    else:
                        self.hold_phase = "holding"
                        self._event(
                            "夹爪闭合确认通过。请手动定位 A 点，停稳后点击记录。"
                        )
                while not self.closed.wait(0.05):
                    with self.mu:
                        if epoch != self.epoch:
                            break
                    feedback = guard.check()
                    with self.mu:
                        self.hold_feedback = feedback
        except Exception as exc:
            error = str(exc)
        finally:
            with self.mu:
                self.hold = None
                self.hold_feedback = None
                self.hold_phase = "fault" if error else "stopped"
                if error:
                    self.epoch += 1
                    # Keep the fault latched, but show the actual cleanup evidence.
                    self.stop_error = error
                    outcome = (
                        guard.stop_outcome()
                        if hasattr(guard, "stop_outcome")
                        else "unconfirmed"
                    )
                    if outcome == "not_commanded":
                        self.hold_phase = "fault"
                        self._event(
                            "夹爪启动检查失败：未发送闭合命令；请检查激活／就绪状态。"
                            + error
                        )
                    elif outcome == "confirmed":
                        self.hold_phase = "fault"
                        self._event(
                            "夹爪保持故障，STOP 已得到反馈确认；不会自动重试。" + error
                        )
                    else:
                        self.hold_phase = "stop_failed"
                        self._event("夹爪保持故障／停止结果需检查：" + error)
                else:
                    self._event("夹爪保持已结束；未发送张开命令。")

    def _preview(self):
        while not self.closed.is_set():
            try:
                with self.mu:
                    config = self.config
                camera = self.hardware.camera(config)
                if (
                    camera["serial"] != config.camera_serial
                    or not 0 <= time.time() - camera["host_received_s"] <= 1
                ):
                    raise ValueError("相机序列号不匹配或帧过期")
                image = cv2.imdecode(
                    np.frombuffer(
                        base64.b64decode(camera["png_b64"], validate=True), np.uint8
                    ),
                    cv2.IMREAD_COLOR,
                )
                if image is None:
                    raise ValueError("无法解码画面")
                ok, encoded = cv2.imencode(".jpg", image)
                if not ok:
                    raise ValueError("预览编码失败")
                with self.mu:
                    self.jpeg, self.frame_at = encoded.tobytes(), time.time()
                    self.camera_status = {
                        "ok": True,
                        "serial": camera["serial"],
                        "width": camera["width"],
                        "height": camera["height"],
                    }
            except Exception as exc:
                with self.mu:
                    self.camera_status = {"ok": False, "error": str(exc)}
            self.closed.wait(0.25)

    def _analyze(self):
        """Pair board corners with the exact image used for their detection."""
        while not self.closed.is_set():
            with self.mu:
                config, reference = (
                    self.config,
                    copy.deepcopy(self.data["reference"] if self.data else None),
                )
            detected_jpeg, detected_at = None, 0.0
            try:
                frame = self.hardware.camera(config)
                snapshot, raw, _ = snapshot_from_camera(frame, config, self.sessions)
                # Never mix the current preview thread's JPEG with these corners.
                image = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
                ok, encoded = cv2.imencode(".jpg", image)
                if not ok:
                    raise ValueError("无法编码已检测棋盘画面")
                detected_jpeg = encoded.tobytes()
                detected_at = frame["host_received_s"]
                result = {
                    "state": "complete",
                    "corners": len(snapshot["points_px"]),
                    "rms_px": snapshot["reprojection_px"]["rms"],
                    "points_px": snapshot["points_px"],
                    "at": detected_at,
                }
                if reference:
                    check_camera(snapshot["camera"], reference["camera"])
                    distances = np.linalg.norm(
                        np.asarray(snapshot["points_px"]) - reference["points_px"],
                        axis=1,
                    )
                    result["drift_px"] = stats(distances)
            except Exception as exc:
                result = {"state": "incomplete", "message": str(exc), "at": time.time()}
            with self.mu:
                if config == self.config:
                    self.analysis = result
                    self.detected_jpeg = (
                        detected_jpeg if result["state"] == "complete" else None
                    )
                    self.detected_at = detected_at if self.detected_jpeg else 0.0
            self.closed.wait(1)

    def status(self) -> dict:
        """Return bounded UI state, never block on hardware or acquire the session lock."""
        with self.mu:
            records = []
            if self.data:
                for s in self.data["touches"]:
                    record = {
                        k: s.get(k)
                        for k in (
                            "index",
                            "corner",
                            "role",
                            "excluded",
                            "captured_at_s",
                            "point_base_m",
                            "gripper_mode",
                            "gripper_before",
                            "gripper_after",
                            "replaces",
                            "repeat_delta_mm",
                            "before",
                            "after",
                            "exclusion_reason",
                        )
                    }
                    records.append(record)
            current_hash = (
                hashlib.sha256((self.root / "session.json").read_bytes()).hexdigest()
                if self.root
                else None
            )
            return {
                "archived": bool(self.data and self.data.get("archived_at_s")),
                "generation": self.data["generation"] if self.data else None,
                "demo": self.demo,
                "session": str(self.root) if self.root else None,
                "session_id": self.root.name if self.root else None,
                "control_taken": bool(self.owner),
                "hold_phase": self.hold_phase,
                "hold_feedback": self.hold_feedback,
                "stop_error": self.stop_error,
                "gripper_startup": self.gripper_startup,
                "busy": self.busy,
                "job": self.job,
                "message": self.message,
                "config": {
                    "robot_ip": self.data["robot_ip"]
                    if self.data
                    else self.config.reader_command[-1],
                    "camera_serial": self.config.camera_serial,
                    "camera_url": self.config.camera_url,
                },
                "board": self.data["board"] if self.data else None,
                "tip": self.data["tip"] if self.data else None,
                "points_px": self.data["reference"]["points_px"] if self.data else [],
                "image_size": [
                    self.data["reference"]["camera"][k] for k in ("width", "height")
                ]
                if self.data
                else None,
                "records": records,
                "plan": PLAN,
                "queue": self.queue or self._missing(),
                "target": (self.queue or self._missing() or [None])[0],
                "camera": self.camera_status,
                "frame_at": self.frame_at,
                "analysis": self.analysis,
                "arm": self.arm_status,
                "board_check": self.data.get("board_check") if self.data else None,
                "result": self.result,
                "result_stale": bool(
                    self.result
                    and (
                        self.result_hash != current_hash
                        or self.result.get("thresholds_mm") != TOUCH_THRESHOLDS_MM
                        or self.result.get("threshold_comparison")
                        != TOUCH_THRESHOLD_COMPARISON
                        or any(
                            self.result.get("counts", {}).get(role, 0) < expected
                            for role, expected in EXPECTED_COUNTS.items()
                        )
                    )
                ),
                "result_file": self.result_file,
                "events": self.events,
            }

    def submit(self, action: str, payload: dict, lease: str, request_id: str):
        """Accept one idempotent operation; a slow operation never blocks STOP."""
        if not isinstance(request_id, str) or not 8 <= len(request_id) <= 100:
            raise ValueError("请求必须带唯一编号")
        allowed = {
            "init",
            "load",
            "preflight",
            "start",
            "capture",
            "repeat",
            "exclude",
            "reset",
            "archive",
            "restore",
            "geometry",
            "check_solve",
            "solve",
        }
        if action not in allowed:
            raise ValueError("未知操作")
        with self.mu:
            self._authorized(lease)
            if not isinstance(payload, dict):
                raise ValueError("操作参数必须是对象")
            signature = json.dumps([action, payload], sort_keys=True)
            key = (lease, request_id)
            if key in self.request_ids:
                prior = self.request_ids[key]
                if prior[0] != signature:
                    raise ValueError("同一请求编号不能复用于不同操作")
                return prior[1]
            if self.busy:
                raise ValueError("操作进行中，请勿重复提交")
            if action != "capture" and self.hold_phase in (
                "starting",
                "holding",
                "stopping",
            ):
                raise ValueError("请先停止夹爪保持，再修改会话或求解")
            if action not in ("init", "load", "restore") and not self.data:
                raise ValueError("请先建立或载入会话")
            if action in ("reset", "archive", "exclude"):
                if (
                    payload.get("session") != self.root.name
                    or payload.get("generation") != self.data["generation"]
                ):
                    raise ValueError("会话或采样版本已变化，请刷新后重新确认")
            if action == "start" and (
                self.stop_error or payload.get("clear_confirmed") is not True
            ):
                raise ValueError("请确认夹爪开合区域已清空；故障后禁止自动重启")
            if action == "capture":
                if self.hold_phase != "holding" or not self.hold or not self.queue:
                    raise ValueError("夹爪保持未就绪或无待采点")
                if (
                    payload.get("corner") != self.queue[0]["corner"]
                    or payload.get("generation") != self.data["generation"]
                ):
                    raise ValueError("目标或采样版本已改变，请刷新后重试")
                if payload.get("contact_confirmed") is not True:
                    raise ValueError("请确认 A 点已接触目标并停稳")
                self.hold.check()
            self.busy = action
            self.job = {"id": request_id, "action": action, "status": "running"}
            response = {"accepted": True, "id": request_id}
            self.request_ids[key] = (signature, response)
            if len(self.request_ids) > 1000:
                del self.request_ids[next(iter(self.request_ids))]
            epoch = self.epoch
            self.executor.submit(self._operate, action, copy.deepcopy(payload), epoch)
            return response

    def _commit_allowed(self, epoch):
        if epoch != self.epoch or self.closed.is_set():
            raise ValueError("操作已取消，未保存本次数据")

    def _snapshot(self, config, root, board=None):
        snapshot, raw, annotated = snapshot_from_camera(
            self.hardware.camera(config), config, root
        )
        if board and "pitch_xy_m" in board:
            snapshot = refit_snapshot(snapshot, config, board)
        return snapshot, raw, annotated

    def _operate(self, action, payload, epoch):
        try:
            with self.mu:
                root, data = self.root, copy.deepcopy(self.data)
                config = self.config
            if action == "init":
                spans = np.asarray(payload.get("spans_mm"), dtype=float)
                if (
                    spans.shape != (2,)
                    or not np.isfinite(spans).all()
                    or np.any(spans <= 0)
                    or np.any(spans > 2000)
                ):
                    raise ValueError("请输入有效的 6 格、9 格实测跨度（mm）")
                snapshot, raw, annotated = self._snapshot(config, self.sessions)
                board = {
                    k: v for k, v in config.board_metadata.items() if k != "square_m"
                }
                board.update(
                    pitch_xy_m=(spans / 1000 / [6, 9]).tolist(),
                    measured_inner_corner_spans_m=(spans / 1000).tolist(),
                    span_intervals=[6, 9],
                    measurement_source="Operator entered measured spans in workbench",
                )
                snapshot = refit_snapshot(snapshot, config, board)
                tip = json.loads(DEFAULT_TIP.read_text())
                load_tip(tip)
                stamp = datetime.now(ZoneInfo("Asia/Shanghai")).strftime(
                    "%Y%m%d_%H%M%S_%f"
                )
                newroot = self.sessions / (
                    ("demo_" if self.demo else "") + "d435i_touch_" + stamp
                )
                fresh = {
                    "schema": "rpent.fixed_board_touch.v1",
                    "simulation": self.demo,
                    "config": config.__dict__,
                    "robot_ip": config.reader_command[-1],
                    "board": board,
                    "tip": tip,
                    "tip_source_sha256": hashlib.sha256(
                        DEFAULT_TIP.read_bytes()
                    ).hexdigest(),
                    "reference": snapshot,
                    "touches": [],
                    "generation": 0,
                    "board_check": None,
                }
                with self.mu:
                    self._commit_allowed(epoch)
                    newroot.mkdir()
                    (newroot / "board.png").write_bytes(raw)
                    (newroot / "board_numbered.png").write_bytes(annotated)
                    atomic_json(newroot / "session.json", fresh)
                    self._load(newroot)
                    self._event(
                        "已锁定 70 个角点。请查看参考图编号；相机与棋盘保持固定。"
                    )
            elif action == "load":
                name = payload.get("name", "")
                if (
                    not isinstance(name, str)
                    or Path(name).name != name
                    or name in ("", ".", "..")
                ):
                    raise ValueError("无效会话名称")
                target = (self.sessions / name).resolve()
                if target.parent != self.sessions:
                    raise ValueError("会话路径不在允许目录")
                with self.mu:
                    self._commit_allowed(epoch)
                    self._load(target)
            elif action == "reset":
                with self.mu:
                    self._commit_allowed(epoch)
                    backup = root / f"session_before_reset_{time.time_ns()}.json"
                    backup.write_bytes((root / "session.json").read_bytes())
                    for sample in self._active():
                        sample["excluded"] = True
                        sample["exclusion_reason"] = (
                            "Operator cleared active captures; original retained in history"
                        )
                    self.data["generation"] += 1
                    self.data["board_check"] = None
                    self.queue = []
                    self._save()
                    self._event(
                        "本轮有效采样已清空，可重新采集；历史记录和备份保留。若棋盘移动，请新建会话。"
                    )
            elif action == "archive":
                with self.mu:
                    self._commit_allowed(epoch)
                    self.data["archived_at_s"] = time.time()
                    self._save()
                    name = self.root.name
                    self.file_lock.__exit__(None, None, None)
                    self.file_lock = None
                    self.root = self.data = None
                    self.queue = []
                    self.result = self.result_hash = self.result_file = None
                    self.arm_status = None
                    self._event(
                        f"已移除旧会话 {name}（可恢复归档，未永久删除），可以建立新会话。"
                    )
            elif action == "restore":
                name = payload.get("name", "")
                if (
                    not isinstance(name, str)
                    or Path(name).name != name
                    or name in ("", ".", "..")
                ):
                    raise ValueError("无效会话名称")
                target = (self.sessions / name).resolve()
                if target.parent != self.sessions:
                    raise ValueError("会话路径不在允许目录")
                with self.mu:
                    self._commit_allowed(epoch)
                    with locked_session(target) as archived:
                        if bool(
                            archived.get("simulation", False)
                        ) != self.demo or not archived.get("archived_at_s"):
                            raise ValueError("不是可恢复的已归档会话")
                        archived.pop("archived_at_s")
                        atomic_json(target / "session.json", archived)
                    self._event(f"已恢复会话 {name}，请在会话列表选择载入。")
            elif action in ("start", "preflight"):
                arm = self.hardware.preflight(data, root)
                with self.mu:
                    self._commit_allowed(epoch)
                    self.arm_status = arm
                    if action == "preflight":
                        self._event("机械臂只读检查通过；没有移动机械臂。")
                    else:
                        if not self.queue:
                            self.queue = self._missing()
                        if not self.queue:
                            raise ValueError("全部计划点已完成；请选点复测或复查求解")
                        guard = self.hardware.hold(root)
                        self.hold, self.hold_phase = guard, "starting"
                        self.hold_thread = threading.Thread(
                            target=self._run_hold, args=(guard, epoch), daemon=True
                        )
                        self.hold_thread.start()
                        self._event(
                            "正在闭合夹爪，等待反馈确认；请勿触碰夹爪开合区域。"
                        )
            elif action == "capture":
                with self.mu:
                    item, guard = copy.deepcopy(self.queue[0]), self.hold
                    before = guard.check()
                # Keep old repeat measurement active until successful new measurement commits.
                working = copy.deepcopy(data)
                for s in working["touches"]:
                    if s["corner"] == item["corner"] and not s.get("excluded"):
                        s["excluded"] = True
                sample = self.hardware.touch(working, item, root)
                after = guard.check()
                sample.update(
                    gripper_before=before,
                    gripper_after=after,
                    gripper_settings=dict(guard.settings),
                    gripper_mode="automatic",
                )
                with self.mu:
                    self._commit_allowed(epoch)
                    guard.check()
                    old = next(
                        (s for s in self._active() if s["corner"] == item["corner"]),
                        None,
                    )
                    if old:
                        sample["replaces"] = old["index"]
                        sample["repeat_delta_mm"] = float(
                            np.linalg.norm(
                                np.array(sample["point_base_m"]) - old["point_base_m"]
                            )
                            * 1000
                        )
                        old["excluded"] = True
                        old["exclusion_reason"] = (
                            "Replaced only after successful operator-requested repeat"
                        )
                    self.data["touches"].append(sample)
                    self.data["generation"] += 1
                    self.data["board_check"] = None
                    self._save()
                    self.queue.pop(0)
                    self._event(
                        f"已保存样本 {sample['index']}，角点 {item['corner']}。"
                    )
                    if not self.queue:
                        self.stop("本轮采集完成，停止夹爪保持；请移开机械臂后复查。")
            elif action == "repeat":
                indices = payload.get("indices", [])
                if (
                    not isinstance(indices, list)
                    or not indices
                    or len(indices) != len(set(indices))
                ):
                    raise ValueError("请选择要复测的有效记录")
                active = {s["index"]: s for s in self._active()}
                if any(type(i) is not int or i not in active for i in indices):
                    raise ValueError("复测记录已改变，请刷新")
                with self.mu:
                    self._commit_allowed(epoch)
                    self.queue = [
                        {"corner": active[i]["corner"], "role": active[i]["role"]}
                        for i in indices
                    ]
                    self._event("复测队列已设置。旧点仍有效；成功保存新点后才替换。")
            elif action == "exclude":
                with self.mu:
                    self._commit_allowed(epoch)
                    sample = next(
                        (
                            s
                            for s in self._active()
                            if s["index"] == payload.get("index")
                        ),
                        None,
                    )
                    if not sample:
                        raise ValueError("有效记录不存在")
                    sample["excluded"] = True
                    sample["exclusion_reason"] = "Operator excluded in workbench"
                    self.data["generation"] += 1
                    self.data["board_check"] = None
                    self.queue = []
                    self._save()
                    self._event("记录已排除但未删除；旧求解结果已过期。")
            elif action == "geometry":
                spans = np.asarray(payload.get("spans_mm"), dtype=float)
                if (
                    spans.shape != (2,)
                    or not np.isfinite(spans).all()
                    or np.any(spans <= 0)
                    or np.any(spans > 2000)
                ):
                    raise ValueError("实测跨度必须是两个有效的正数（mm）")
                board = {k: v for k, v in data["board"].items() if k != "square_m"}
                board.update(
                    pitch_xy_m=(spans / 1000 / [6, 9]).tolist(),
                    measured_inner_corner_spans_m=(spans / 1000).tolist(),
                    measurement_source="Operator ruler measurements; not robot-fitted scale",
                )
                data["reference"] = refit_snapshot(data["reference"], config, board)
                for sample in data["touches"]:
                    sample["point_board_m"] = corner_point(
                        tuple(sample["corner"]), config, board
                    ).tolist()
                data["board"] = board
                data["generation"] += 1
                data["board_check"] = None
                with self.mu:
                    self._commit_allowed(epoch)
                    backup = root / f"session_geometry_backup_{time.time_ns()}.json"
                    backup.write_bytes((root / "session.json").read_bytes())
                    self.data = data
                    self.queue = []
                    self._save()
                    self._event(
                        "已按实测跨度重算棋盘位姿；原始触点未变，需重新复查求解。"
                    )
            elif action in ("check_solve", "solve"):
                if action == "check_solve":
                    with self.mu:
                        self._commit_allowed(epoch)
                        self.data["board_check"] = None
                        self._save()
                    snapshot, raw, annotated = self._snapshot(
                        config, root, data["board"]
                    )
                    check_camera(snapshot["camera"], data["reference"]["camera"])
                    drift = stats(
                        np.linalg.norm(
                            np.array(snapshot["points_px"])
                            - data["reference"]["points_px"],
                            axis=1,
                        )
                    )
                    if drift["rms"] > 1 or drift["max"] > 2:
                        raise ValueError(
                            f"棋盘与参考图不一致：RMS {drift['rms']:.2f}px，最大 {drift['max']:.2f}px；没有自动替换参考"
                        )
                    with self.mu:
                        self._commit_allowed(epoch)
                        name = f"web_board_check_{time.time_ns()}"
                        (root / f"{name}.png").write_bytes(raw)
                        (root / f"{name}_numbered.png").write_bytes(annotated)
                        self.data["board_check"] = {
                            "generation": self.data["generation"],
                            "corner_drift_px": drift,
                            "snapshot": snapshot,
                            "image": f"{name}.png",
                        }
                        self._save()
                        data = copy.deepcopy(self.data)
                result = solve_session(data)
                result["simulation"] = self.demo
                result["validation_notice"] = (
                    "Validation points stay out of the fit. Repeated tuning against these holdouts does not establish fresh independent accuracy."
                )
                with self.mu:
                    self._commit_allowed(epoch)
                    digest = hashlib.sha256(
                        (root / "session.json").read_bytes()
                    ).hexdigest()
                    result["source_session_sha256"] = digest
                    name = f"touch_result_{time.time_ns()}.json"
                    write_json(root / name, result)
                    self.result, self.result_hash, self.result_file = (
                        result,
                        digest,
                        name,
                    )
                    self._event(
                        "求解完成：通过既定触碰误差门限；结果未自动启用。"
                        if result["quality_passed"]
                        else "求解未通过门限：请检查每点残差，不会放宽门限或自动删除点。"
                    )
            with self.mu:
                self.job = {**self.job, "status": "completed"}
        except Exception as exc:
            LOGGER.warning("Workbench operation %s: %s", action, exc)
            with self.mu:
                self.job = {**self.job, "status": "failed", "error": str(exc)}
                self._event(str(exc))
        finally:
            with self.mu:
                self.busy = None

    def close(self) -> None:
        """Stop gripper before releasing the session; do not wait on network UI calls."""
        self.stop("服务退出：停止保持，不发送张开命令", release=True)
        self.closed.set()
        if self.hold_thread:
            self.hold_thread.join(timeout=5)
        self.executor.shutdown(wait=True, cancel_futures=True)
        for thread in (self.watchdog, self.preview_thread, self.analysis_thread):
            if thread.is_alive():
                thread.join(timeout=4)
        if self.file_lock:
            self.file_lock.__exit__(None, None, None)
            self.file_lock = None


def make_handler(app: Workbench, token: str):
    """Serve exact static routes and authenticated, origin-checked local API calls."""

    class Handler(BaseHTTPRequestHandler):
        def setup(self):
            super().setup()
            self.connection.settimeout(5)

        def log_message(self, fmt, *args):
            LOGGER.debug(fmt, *args)

        def reply(
            self, code, body, content_type="application/json", extra_headers=None
        ):
            try:
                self.send_response(code)
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                for key, value in (extra_headers or {}).items():
                    self.send_header(key, value)
                self.send_header("X-Content-Type-Options", "nosniff")
                self.send_header("Referrer-Policy", "no-referrer")
                self.send_header(
                    "Content-Security-Policy",
                    "default-src 'self'; img-src 'self' blob: data:; script-src 'self'; style-src 'self'; connect-src 'self'; frame-ancestors 'none'",
                )
                self.end_headers()
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                self.close_connection = True

        def valid_host(self):
            host = self.headers.get("Host", "")
            return host in (
                f"127.0.0.1:{self.server.server_port}",
                f"localhost:{self.server.server_port}",
            )

        def authenticated(self):
            return self.valid_host() and token_equal(
                self.headers.get("X-Workbench-Token"), token
            )

        def do_GET(self):
            path = urllib.parse.urlsplit(self.path).path
            if not self.valid_host():
                self.reply(403, b'{"error":"Invalid Host"}')
                return
            static = {
                "/": ("touch_workbench.html", "text/html; charset=utf-8"),
                "/app.js": ("touch_workbench.js", "text/javascript; charset=utf-8"),
                "/style.css": ("touch_workbench.css", "text/css; charset=utf-8"),
            }
            if path in static:
                name, kind = static[path]
                self.reply(200, (HERE / name).read_bytes(), kind)
                return
            if not self.authenticated():
                self.reply(403, b'{"error":"Token required"}')
                return
            try:
                if path == "/api/status":
                    status = app.status()
                    self.reply(200, json.dumps(status, allow_nan=False).encode())
                elif path in ("/api/sessions", "/api/archives"):
                    names = []
                    for p in sorted(app.sessions.glob("*/session.json"), reverse=True):
                        try:
                            d = json.loads(p.read_text())
                            if (
                                d.get("schema") == "rpent.fixed_board_touch.v1"
                                and bool(d.get("simulation", False)) == app.demo
                                and bool(d.get("archived_at_s"))
                                == (path == "/api/archives")
                            ):
                                names.append(p.parent.name)
                        except (OSError, ValueError):
                            pass
                    self.reply(200, json.dumps(names[:100]).encode())
                elif path == "/api/frame":
                    with app.mu:
                        # The returned pixels and X-Detection metadata are one atomic
                        # snapshot. On failed/stale detection use the newest raw preview
                        # with no points, never coordinates from a previous frame.
                        detected = (
                            app.detected_jpeg is not None
                            and 0 <= time.time() - app.detected_at <= 3
                            and app.analysis.get("state") == "complete"
                        )
                        if detected:
                            frame, captured_at = app.detected_jpeg, app.detected_at
                            info = {
                                "state": "complete",
                                "points_px": app.analysis["points_px"],
                                "captured_at_s": captured_at,
                                "rms_px": app.analysis["rms_px"],
                            }
                        else:
                            frame, captured_at = app.jpeg, app.frame_at
                            info = {
                                "state": "incomplete",
                                "points_px": [],
                                "captured_at_s": captured_at,
                            }
                    if frame is None or not 0 <= time.time() - captured_at <= 3:
                        raise ValueError("暂无新鲜相机预览")
                    self.reply(
                        200,
                        frame,
                        "image/jpeg",
                        {
                            "X-Detection": json.dumps(
                                info, separators=(",", ":"), allow_nan=False
                            )
                        },
                    )
                elif path in (
                    "/api/reference",
                    "/api/numbered",
                    "/api/result",
                    "/api/manifest",
                    "/api/contact",
                ):
                    with app.mu:
                        if path == "/api/contact":
                            p = (
                                HERE
                                / "validation/robotiq_contact_corner_confirmation.png"
                            )
                        elif not app.root:
                            raise ValueError("请先载入会话")
                        elif path == "/api/reference":
                            p = app.root / "board.png"
                        elif path == "/api/numbered":
                            p = app.root / "board_numbered.png"
                        elif path == "/api/manifest":
                            p = app.root / "session.json"
                        elif not app.result_file:
                            raise ValueError("尚无求解结果")
                        else:
                            p = app.root / app.result_file
                        body = p.read_bytes()
                    self.reply(
                        200,
                        body,
                        "image/png" if p.suffix == ".png" else "application/json",
                    )
                else:
                    self.reply(404, b'{"error":"Not found"}')
            except Exception as exc:
                self.reply(409, json.dumps({"error": str(exc)}).encode())

        def do_POST(self):
            path = urllib.parse.urlsplit(self.path).path
            origin = self.headers.get("Origin")
            expected = f"http://{self.headers.get('Host', '')}"
            if not self.authenticated() or origin != expected:
                self.reply(403, b'{"error":"Invalid token or origin"}')
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 8192:
                    raise ValueError("Invalid body size")
                payload = json.loads(self.rfile.read(length))
                if not isinstance(payload, dict):
                    raise ValueError("Expected JSON object")
                lease = self.headers.get("X-Control-Lease", "")
                if path == "/api/claim":
                    result = {"lease": app.claim()}
                elif path == "/api/heartbeat":
                    app.heartbeat(lease)
                    result = {"ok": True}
                elif path in ("/api/stop", "/api/release"):
                    # Any authenticated local viewer may request STOP, but not motion.
                    if path == "/api/release":
                        with app.mu:
                            app._authorized(lease)
                    app.stop(release=path == "/api/release")
                    result = {"ok": True, "stop_requested": True}
                elif path == "/api/action":
                    result = app.submit(
                        payload.get("action"),
                        payload.get("payload", {}),
                        lease,
                        self.headers.get("X-Request-ID", ""),
                    )
                else:
                    self.reply(404, b'{"error":"Not found"}')
                    return
                self.reply(200, json.dumps(result, allow_nan=False).encode())
            except PermissionError as exc:
                self.reply(403, json.dumps({"error": str(exc)}).encode())
            except Exception as exc:
                self.reply(409, json.dumps({"error": str(exc)}).encode())

    return Handler


def main():
    """Start a localhost-only workbench; the launch URL grants local API access."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session", type=Path)
    parser.add_argument("--sessions-dir", type=Path)
    parser.add_argument("--port", type=int, default=8768)
    parser.add_argument(
        "--demo",
        action="store_true",
        help="Synthetic hardware only; separate sessions directory",
    )
    parser.add_argument(
        "--reader",
        type=Path,
        default=HERE.parent / "build/calibration_tools/read_franka_state",
    )
    parser.add_argument("--robot-ip", default="172.16.0.60")
    parser.add_argument(
        "--camera-backend", choices=("kinect2", "realsense"), default="kinect2"
    )
    parser.add_argument("--camera-url")
    parser.add_argument("--camera-serial")
    parser.add_argument(
        "--no-camera-autostart",
        action="store_true",
        help="Check/reuse the raw camera service without starting a missing service",
    )
    parser.add_argument(
        "--no-gripper-autostart",
        action="store_true",
        help="Disable startup activation; ready feedback remains required for capture",
    )
    parser.add_argument("--gripper-tool", type=Path, default=DEFAULT_TOOL)
    parser.add_argument("--gripper-profile", type=Path, default=DEFAULT_PROFILE)
    args = parser.parse_args()
    args.camera_url = args.camera_url or (
        "http://127.0.0.1:8766/raw/base"
        if args.camera_backend == "kinect2"
        else "http://127.0.0.1:8765/raw/base"
    )
    args.camera_serial = args.camera_serial or (
        "277805633947" if args.camera_backend == "kinect2" else "335222074065"
    )
    if not 1 <= args.port <= 65535:
        parser.error("Invalid port")
    logging.basicConfig(level=logging.INFO)
    sessions = args.sessions_dir or HERE / (
        "demo_sessions" if args.demo else "sessions"
    )
    if args.session and args.session.resolve().parent != sessions.resolve():
        parser.error("Session must be directly within --sessions-dir")
    config = CaptureConfig(
        "single",
        args.camera_serial,
        args.camera_url,
        (str(args.reader.resolve()), args.robot_ip),
        squares_x=8,
        squares_y=11,
        square_m=0.029,
        board_type="checkerboard",
    )
    hardware = (
        DemoHardware()
        if args.demo
        else Hardware(args.gripper_tool, args.gripper_profile)
    )
    try:
        app = Workbench(sessions, config, hardware, args.session, demo=args.demo)
    except (ValueError, OSError) as error:
        parser.exit(
            2,
            f"无法载入会话：{error}。请先正常退出占用该会话的工作台／CLI；不要删除 .lock 文件。\n",
        )
    token = secrets.token_urlsafe(32)

    def interrupt(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    camera_service = None
    try:
        with ThreadingHTTPServer(
            ("127.0.0.1", args.port), make_handler(app, token)
        ) as server:
            if not args.demo:
                # Existing sessions own their camera URL/serial and image geometry.
                camera_service = CameraServiceStartup(
                    app.config.camera_url,
                    app.config.camera_serial,
                    app.data["reference"]["camera"] if app.data else None,
                    auto_start=not args.no_camera_autostart,
                    backend=(
                        "kinect2"
                        if app.data["reference"]["camera"].get("timestamp_domain")
                        == "kinect_v2"
                        else "realsense"
                    )
                    if app.data
                    else args.camera_backend,
                )
                startup = camera_service.ensure()
                with app.mu:
                    app._event(startup["message"])
                if startup["state"] == "unavailable":
                    LOGGER.warning("%s", startup["message"])
            if not args.demo and not args.no_gripper_autostart:
                LOGGER.warning(
                    "Backend startup will check/activate Robotiq if needed; keep the gripper area clear. Use --no-gripper-autostart to disable."
                )
            gripper_startup = startup_check(
                not args.no_gripper_autostart,
                args.demo,
                args.gripper_tool,
                args.gripper_profile,
                HERE.parent / "logs/calibration_gripper_startup.log",
            )
            with app.mu:
                app.gripper_startup = gripper_startup
                app._event(gripper_startup["message"])
                if gripper_startup["state"] == "failed":
                    app.stop_error = gripper_startup["error"]
                    app.hold_phase = "fault"
            app.start_workers()
            print(f"Open http://127.0.0.1:{args.port}/#token={token}", flush=True)
            LOGGER.info(
                "Demo=%s. Startup activation checked; closing to a contact target still requires browser confirmation.",
                args.demo,
            )
            server.serve_forever()
    except KeyboardInterrupt:
        LOGGER.info("Workbench shutting down")
    finally:
        try:
            app.close()
        finally:
            if camera_service is not None:
                camera_service.close()


if __name__ == "__main__":
    main()
