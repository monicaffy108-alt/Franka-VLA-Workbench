# Copyright 2026 The RPent Authors. Apache-2.0.
"""离线验证受监督抓取放置的流程和安全停止条件。"""

import numpy as np
import pytest

from robots.franka.pick_place import execute_pick_place, select_pink_pixel
from rpent.utils.rpc.rpc_client import RpcError


class FakeRpc:
    def __init__(self):
        self.enabled = False
        self.contact_fault = False
        self.calls = []

    def call(self, method, kwargs=None, timeout_s=None):
        del timeout_s
        self.calls.append((method, kwargs))
        if method == "env.control_status":
            return {
                "motion_enabled": self.enabled,
                "busy": False,
                "stream_owner": None,
                "last_fault": {
                    "feedback": {
                        "gripper_width": getattr(self, "last_gripper_width", 0.0)
                    }
                }
                if self.contact_fault
                else None,
            }
        if method == "env.set_motion_enabled":
            self.enabled = kwargs["enabled"]
            return self.call("env.control_status")
        if method == "env.stop":
            self.enabled = False
            return {
                "motion_enabled": False,
                "pi05_bridge": {"running": False, "command_thread_alive": False},
            }
        raise AssertionError(method)


class FakeEnv:
    def __init__(self, rpc, *, contact_fault=False, gripped=True):
        self.rpc = rpc
        self.contact_fault = contact_fault
        self.gripped = gripped
        self.pose = np.array([0.30, 0.01, 0.04])
        self.width = 0.085
        self.moves = []

    def get_robot_state(self):
        return {
            "raw_base_state": {
                "tcp_pose": [*self.pose, 1.0, 0.0, 0.0, 0.0],
                "driver_state": {"gripper_width": self.width},
            },
            "control": {"motion_enabled": self.rpc.enabled},
        }

    def get_observation(self):
        return {
            "main_images": np.zeros((4, 4, 3), dtype=np.uint8),
            "wrist_images": np.zeros((4, 4, 3), dtype=np.uint8),
            "main_depths": np.ones((4, 4), dtype=np.float32),
            "wrist_depths": np.ones((4, 4), dtype=np.float32),
        }

    def move_delta(self, delta):
        assert self.rpc.enabled
        delta = np.asarray(delta, dtype=float)
        self.moves.append(delta)
        self.pose += delta
        return {"ok": True}

    def set_gripper(self, *, open):
        assert self.rpc.enabled
        if open:
            self.width = 0.085
            return {"ok": True}
        self.width = 0.024 if self.gripped else 0.0
        if self.contact_fault:
            self.rpc.contact_fault = True
            self.rpc.last_gripper_width = self.width
            self.rpc.enabled = False
            raise RpcError(
                "env.set_gripper",
                "DROID action chunk was cancelled by disarm: "
                "pi0.5 bridge unavailable: task made no measurable progress",
            )
        return {"ok": True}


def confirmation(answers):
    remaining = iter(answers)

    def confirm(_question, _choices):
        return next(remaining)

    return confirm


def test_contact_fault_requires_confirmation_then_completes_placement(tmp_path):
    """有阻力的全闭保护可在人工确认后恢复，并最终释放和停用。"""
    rpc = FakeRpc()
    env = FakeEnv(rpc, contact_fault=True)
    report = execute_pick_place(
        env,
        rpc,
        np.array([0.31, 0.0, 0.01]),
        np.array([0.4, -0.2, 0.15]),
        tmp_path,
        confirm=confirmation(["ready", "grasped", "lifted", "released"]),
    )

    assert report["ok"] is True
    assert report["events"][1]["contact_protection_recovered"] is True
    assert report["final_control"] == {
        "motion_enabled": False,
        "bridge_running": False,
        "command_thread_alive": False,
    }
    np.testing.assert_allclose(env.pose, [0.4, -0.2, 0.15])
    assert env.width == 0.085
    assert [method for method, _ in rpc.calls].count("env.set_motion_enabled") == 2
    assert rpc.calls[-1][0] == "env.stop"
    assert (tmp_path / "grasped_wrist.png").is_file()
    assert (tmp_path / "released_external.png").is_file()


@pytest.mark.parametrize("contact_fault", [False, True])
def test_empty_grip_never_lifts_and_always_disarms(tmp_path, contact_fault):
    """正常空夹和接触错误名下的空夹都不得进入提升或恢复运动。"""
    rpc = FakeRpc()
    env = FakeEnv(rpc, contact_fault=contact_fault, gripped=False)
    with pytest.raises(RuntimeError, match="禁止提升"):
        execute_pick_place(
            env,
            rpc,
            np.array([0.31, 0.0, 0.01]),
            np.array([0.4, -0.2, 0.15]),
            tmp_path,
            confirm=confirmation(["ready"]),
        )

    assert rpc.enabled is False
    assert rpc.calls[-1][0] == "env.stop"
    assert not (tmp_path / "lift_check_wrist.png").exists()
    assert not (tmp_path / "released_wrist.png").exists()


def test_pink_pixel_selection_requires_valid_object_depth():
    """目标像素位于粉红区域，深度缺失时明确拒绝定位。"""
    image = np.zeros((12, 12, 3), dtype=np.uint8)
    image[2:10, 3:9] = [160, 20, 100]
    depth = np.zeros((12, 12), dtype=np.float32)
    depth[2:10, 3:9] = 0.1
    row, col = select_pink_pixel(image, depth)
    assert 2 <= row < 10
    assert 3 <= col < 9

    with pytest.raises(ValueError, match="有效深度像素不足"):
        select_pink_pixel(image, np.zeros_like(depth))
