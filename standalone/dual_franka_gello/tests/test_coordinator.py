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

import sys
import time
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))

from dual_franka_gello.client import ArmTransportError  # noqa: E402
from dual_franka_gello.coordinator import (  # noqa: E402
    CoordinatorConfig,
    DualTeleopCoordinator,
    TeleopMode,
)


class FakeLeader:
    def __init__(self, value: np.ndarray) -> None:
        self.value = value
        self.closed = False

    def read(self) -> np.ndarray:
        return self.value.copy()

    def close(self) -> None:
        self.closed = True


class FakeClient:
    def __init__(self, q: np.ndarray) -> None:
        self.q = q.copy()
        self.dq = np.zeros(7)
        self.home_profile_version = 1
        self.gripper_width = 0.08
        self.gripper_age_s = 0.01
        self.gripper_dispatch_age_s = 0.01
        self.commands: list[dict] = []
        self.holds: list[dict] = []
        self.stopped = False
        self.fault_code = 0
        self.fail_transport = False
        self.state_sequence = 100
        self.applied_pair_sequence = 0
        self.hold_ready = True
        self.auto_apply_commands = True
        self.auto_apply_holds = True
        self.pending_pair_sequence: int | None = None
        self.apply_pending_after_state_calls: int | None = None
        self.state_calls = 0

    def _state(self) -> dict:
        return {
            "ok": True,
            "ready": True,
            "stopping": False,
            "stopped": False,
            "fault_code": self.fault_code,
            "fault": "none" if self.fault_code == 0 else "fault",
            "state_age_s": 0.001,
            "gripper_age_s": self.gripper_age_s,
            "gripper_dispatch_age_s": self.gripper_dispatch_age_s,
            "state_sequence": self.state_sequence,
            "applied_pair_sequence": self.applied_pair_sequence,
            "hold_ready": self.hold_ready,
            "q": self.q.tolist(),
            "dq": self.dq.tolist(),
            "home_profile_version": self.home_profile_version,
            "home_open_supported": True,
            "gripper_open_width": 0.08,
            "gripper_command_deadband": 0.001,
            "gripper_width": self.gripper_width,
            "gripper_max_width": 0.08,
        }

    def claim(self) -> dict:
        return self._state()

    def state(self) -> dict:
        self.state_calls += 1
        if self.pending_pair_sequence is not None:
            if self.apply_pending_after_state_calls is not None:
                self.apply_pending_after_state_calls -= 1
                if self.apply_pending_after_state_calls <= 0:
                    self.applied_pair_sequence = self.pending_pair_sequence
                    self.pending_pair_sequence = None
                    self.hold_ready = True
        self.state_sequence += 1
        return self._state()

    def command(
        self,
        q_target: list[float],
        gripper_width: float,
        *,
        state_sequence: int,
        pair_sequence: int,
        motion_profile: str = "teleop",
    ) -> dict:
        if self.fail_transport:
            raise ArmTransportError("lost ACK")
        value = {
            "q_target": q_target,
            "motion_profile": motion_profile,
            "gripper_width": gripper_width,
            "state_sequence": state_sequence,
            "pair_sequence": pair_sequence,
        }
        self.commands.append(value)
        if motion_profile == "home_open":
            self.gripper_width = gripper_width
        if self.auto_apply_commands:
            self.applied_pair_sequence = pair_sequence
        else:
            self.pending_pair_sequence = pair_sequence
        self.hold_ready = False
        return {
            "ok": True,
            "sequence": len(self.commands),
            "pair_sequence": pair_sequence,
        }

    def hold(self, *, state_sequence: int, pair_sequence: int) -> dict:
        value = {"state_sequence": state_sequence, "pair_sequence": pair_sequence}
        self.holds.append(value)
        if self.auto_apply_holds:
            self.applied_pair_sequence = pair_sequence
            self.hold_ready = True
        else:
            self.pending_pair_sequence = pair_sequence
            self.hold_ready = False
        return {"ok": True, "sequence": len(self.holds), "pair_sequence": pair_sequence}

    def stop(self) -> None:
        self.stopped = True


def build(
    config: CoordinatorConfig | None = None,
) -> tuple[DualTeleopCoordinator, FakeClient, FakeClient, FakeLeader, FakeLeader]:
    left_q = np.zeros(7)
    right_q = np.full(7, 0.1)
    left_client = FakeClient(left_q)
    right_client = FakeClient(right_q)
    left_client.gripper_width = 0.06
    right_client.gripper_width = 0.02
    left_leader = FakeLeader(np.r_[left_q, 0.25])
    right_leader = FakeLeader(np.r_[right_q, 0.75])
    coordinator = DualTeleopCoordinator(
        left_client,
        right_client,
        left_leader,
        right_leader,
        config or CoordinatorConfig(),
    )
    return coordinator, left_client, right_client, left_leader, right_leader


def test_paired_command_and_gripper_mapping() -> None:
    coordinator, left_client, right_client, _, _ = build()
    try:
        coordinator.connect()
        coordinator.enable()
        coordinator.command_once()
        assert (
            left_client.commands[-1]["pair_sequence"]
            == right_client.commands[-1]["pair_sequence"]
        )
        assert left_client.commands[-1]["gripper_width"] == pytest.approx(0.06)
        assert right_client.commands[-1]["gripper_width"] == pytest.approx(0.02)
    finally:
        coordinator.close()


def test_takeover_waits_for_large_alignment_error_when_both_sides_are_held() -> None:
    coordinator, _, _, left_leader, _ = build()
    try:
        coordinator.connect()
        left_leader.value[0] = 0.8
        errors = coordinator.enable()
        assert errors[0] == pytest.approx(0.8)
        assert coordinator.mode is TeleopMode.ALIGNING
        assert not coordinator.alignment_once()
        left_leader.value[0] = 0.02
        assert coordinator.alignment_once()
        assert coordinator.mode is TeleopMode.ACTIVE
    finally:
        coordinator.close()


def test_takeover_requires_both_sides_hold_ready() -> None:
    coordinator, _, right_client, _, _ = build()
    try:
        coordinator.connect()
        right_client.hold_ready = False
        coordinator.enable()
        assert coordinator.mode is TeleopMode.ALIGNING
        assert not coordinator.alignment["ready"]
    finally:
        coordinator.close()


def test_command_ack_does_not_wait_for_rt_pair_application() -> None:
    coordinator, left_client, right_client, _, _ = build()
    try:
        coordinator.connect()
        coordinator.enable()
        left_client.auto_apply_commands = False
        right_client.auto_apply_commands = False
        state_calls = (left_client.state_calls, right_client.state_calls)
        coordinator.command_once()
        assert left_client.state_calls == state_calls[0] + 1
        assert right_client.state_calls == state_calls[1] + 1
        pair_sequence = left_client.commands[-1]["pair_sequence"]
        left_client.applied_pair_sequence = pair_sequence
        right_client.applied_pair_sequence = pair_sequence
        coordinator.refresh_states()
        assert coordinator.mode is TeleopMode.ACTIVE
    finally:
        coordinator.close()


def test_unapplied_pair_timeout_stops_both_sides() -> None:
    coordinator, left_client, right_client, _, _ = build(
        CoordinatorConfig(command_ack_timeout_s=0.01)
    )
    try:
        coordinator.connect()
        coordinator.enable()
        left_client.auto_apply_commands = False
        right_client.auto_apply_commands = False
        coordinator.command_once()
        time.sleep(0.015)
        with pytest.raises(TimeoutError, match="was not applied"):
            coordinator.refresh_states()
        assert coordinator.mode is TeleopMode.STOPPED
        assert left_client.stopped and right_client.stopped
    finally:
        coordinator.close()


def test_hold_settles_across_ticks_without_blocking_operator_input() -> None:
    coordinator, left_client, right_client, _, _ = build()
    try:
        coordinator.connect()
        left_client.auto_apply_holds = False
        right_client.auto_apply_holds = False
        left_client.apply_pending_after_state_calls = 2
        right_client.apply_pending_after_state_calls = 2
        coordinator.hold()
        assert coordinator.mode is TeleopMode.HOLDING
        coordinator.enable()
        assert coordinator.mode is TeleopMode.ALIGNING
        coordinator.refresh_states()
        assert left_client.hold_ready and right_client.hold_ready
        coordinator.enable()
    finally:
        coordinator.close()


def test_robolab_feedback_age_defaults() -> None:
    config = CoordinatorConfig()
    assert config.state_max_age_s == pytest.approx(0.05)
    assert config.gripper_max_age_s == pytest.approx(0.5)


def test_transport_uncertainty_stops_both_sides() -> None:
    coordinator, left_client, right_client, _, _ = build()
    try:
        coordinator.connect()
        coordinator.enable()
        left_client.fail_transport = True
        with pytest.raises(ArmTransportError):
            coordinator.command_once()
        assert coordinator.mode is TeleopMode.STOPPED
        assert left_client.stopped and right_client.stopped
    finally:
        coordinator.close()


def test_single_side_fault_interlocks_both_sides() -> None:
    coordinator, left_client, right_client, _, _ = build()
    try:
        coordinator.connect()
        right_client.fault_code = 3
        with pytest.raises(RuntimeError, match="right daemon fault"):
            coordinator.refresh_states()
        assert left_client.stopped and right_client.stopped
    finally:
        coordinator.close()


HOME = np.array([0.0, -0.6283, 0.0, -2.5133, 0.0, 1.8850, 0.7854])


def build_home():
    left, right = FakeClient(HOME), FakeClient(HOME)
    leaders = (FakeLeader(np.r_[HOME, 1.0]), FakeLeader(np.r_[HOME, 1.0]))
    coordinator = DualTeleopCoordinator(
        left,
        right,
        *leaders,
        CoordinatorConfig(),
        home_targets=(HOME.tolist(), HOME.tolist()),
    )
    return coordinator, left, right


def test_startup_requires_home_then_separate_takeover(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr(
        "dual_franka_gello.coordinator.time.monotonic", lambda: clock[0]
    )
    coordinator, left, right = build_home()
    try:
        coordinator.connect()
        with pytest.raises(RuntimeError, match="complete startup home"):
            coordinator.enable()
        assert not left.commands and not right.commands
        coordinator.start_home()
        # Home neither reads the leaders nor applies their closed-gripper command.
        monkeypatch.setattr(
            coordinator, "read_leaders", lambda: pytest.fail("GELLO read during home")
        )
        for _ in range(120):
            clock[0] += 0.01
            if coordinator.home_once():
                break
        assert coordinator.startup_home_complete
        assert coordinator.mode is TeleopMode.HOLDING
        assert left.commands[-1]["motion_profile"] == "home_open"
        assert right.commands[-1]["gripper_width"] == 0.08
        assert left.commands[-1]["pair_sequence"] == right.commands[-1]["pair_sequence"]
        # A large leader mismatch keeps both followers held after home.
        leaders = (np.r_[HOME + 0.8, 0.0], np.r_[HOME, 0.0])
        assert coordinator.enable(leaders)[0] == pytest.approx(0.8)
        assert coordinator.mode is TeleopMode.ALIGNING
    finally:
        coordinator.close()


def test_cancel_home_requires_restart_before_takeover():
    coordinator, left, right = build_home()
    try:
        coordinator.connect()
        coordinator.start_home()
        coordinator.home_once()
        coordinator.hold()
        assert coordinator.mode is TeleopMode.HOLDING
        assert not coordinator.startup_home_complete
        with pytest.raises(RuntimeError, match="complete startup home"):
            coordinator.enable()
        left.q[0] += 0.2
        coordinator.start_home()
        assert coordinator.home_paths[0].start[0] == pytest.approx(0.2)
    finally:
        coordinator.close()


def test_home_rejects_old_daemon_before_targets():
    coordinator, left, right = build_home()
    try:
        coordinator.connect()
        right.home_profile_version = None
        with pytest.raises(RuntimeError, match="rebuild and restart"):
            coordinator.start_home()
        assert not left.commands and not right.commands
    finally:
        coordinator.close()


def test_home_loop_stall_stops_both_arms(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr(
        "dual_franka_gello.coordinator.time.monotonic", lambda: clock[0]
    )
    coordinator, left, right = build_home()
    try:
        coordinator.connect()
        coordinator.start_home()
        clock[0] += 0.201
        with pytest.raises(RuntimeError, match="200 ms"):
            coordinator.home_once()
        assert left.stopped and right.stopped
    finally:
        coordinator.close()


def test_home_waits_for_slower_arm_without_timing_out_settled_peer(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr(
        "dual_franka_gello.coordinator.time.monotonic", lambda: clock[0]
    )
    coordinator, left, right = build_home()
    right.q[0] = 1.5
    try:
        coordinator.connect()
        duration = coordinator.start_home()
        assert duration == pytest.approx(5.625)
        for _ in range(1600):
            clock[0] += 0.01
            if coordinator.home_once():
                break
            right.q = np.array(right.commands[-1]["q_target"])
        assert coordinator.startup_home_complete
        assert coordinator.mode is TeleopMode.HOLDING
    finally:
        coordinator.close()


def test_home_failure_to_settle_stops_both_arms(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr(
        "dual_franka_gello.coordinator.time.monotonic", lambda: clock[0]
    )
    coordinator, left, right = build_home()
    try:
        coordinator.connect()
        coordinator.start_home()
        right.q[0] += 0.1
        with pytest.raises(RuntimeError, match="right startup home failed to settle"):
            for _ in range(1120):
                clock[0] += 0.01
                coordinator.home_once()
        assert left.stopped and right.stopped
    finally:
        coordinator.close()


def test_arm_staleness_reports_snapshot_and_still_stops_pair(monkeypatch):
    coordinator, left, right, _, _ = build()
    try:
        coordinator.connect()
        reply = left._state()
        reply.update(
            state_age_s=0.075,
            callback_count=39274,
            max_callback_gap_s=0.004,
            max_host_callback_gap_s=0.061,
            max_callback_work_s=0.00008,
            control_command_success_rate=0.75,
        )
        monkeypatch.setattr(left, "state", lambda: reply)
        with pytest.raises(RuntimeError) as caught:
            coordinator.refresh_states()
        message = str(caught.value)
        assert "left arm state is stale: age=0.075000s" in message
        assert f"limit={coordinator.config.state_max_age_s:.6f}s" in message
        assert "detected_mono_s=" in message
        assert "'callback_count': 39274" in message
        assert "'max_callback_gap_s': 0.004" in message
        assert "'max_host_callback_gap_s': 0.061" in message
        assert "'max_callback_work_s': 8e-05" in message
        assert "'control_command_success_rate': 0.75" in message
        assert left.stopped and right.stopped
    finally:
        coordinator.close()


def test_true_gripper_staleness_still_stops_pair_with_measured_ages():
    coordinator, left, right, _, _ = build()
    try:
        coordinator.connect()
        left.gripper_age_s = 0.55
        left.gripper_dispatch_age_s = 0.9
        with pytest.raises(
            RuntimeError,
            match=(
                r"left gripper state is stale: age=0.550s limit=0.500s, dispatcher_age=0.900s"
            ),
        ):
            coordinator.refresh_states()
        assert left.stopped and right.stopped
    finally:
        coordinator.close()


def test_fresh_feedback_not_rejected_for_slow_command_dispatch():
    coordinator, left, _, _, _ = build()
    try:
        coordinator.connect()
        left.gripper_dispatch_age_s = 0.9
        coordinator.refresh_states()
        assert coordinator.mode is TeleopMode.HOLDING
    finally:
        coordinator.close()


@pytest.mark.parametrize("settles", [True, False])
def test_hold_heartbeats_continue_while_physical_stop_settles(monkeypatch, settles):
    clock = [100.0]
    monkeypatch.setattr(
        "dual_franka_gello.coordinator.time.monotonic", lambda: clock[0]
    )
    coordinator, left, right, _, _ = build()
    try:
        coordinator.connect()
        coordinator.enable()
        # Commands are applied promptly, but the physical Hand/arm takes longer.
        for client in (left, right):
            original_hold = client.hold

            def delayed_hold(*, _client=client, _hold=original_hold, **kwargs):
                result = _hold(**kwargs)
                _client.hold_ready = settles and clock[0] >= 101.0
                return result

            monkeypatch.setattr(client, "hold", delayed_hold)
        coordinator.hold()
        for _ in range(120 if settles else 999):
            clock[0] += 0.01
            coordinator.hold()
        assert not left.stopped and not right.stopped
        assert len(left.holds) > 100
        if settles:
            coordinator.enable()
            assert coordinator.mode is TeleopMode.ACTIVE
        else:
            clock[0] += 0.02
            with pytest.raises(TimeoutError, match="did not enter hold within 10 s"):
                coordinator.refresh_states()
            assert left.stopped and right.stopped
    finally:
        coordinator.close()


def test_unapplied_hold_still_uses_command_ack_timeout(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr(
        "dual_franka_gello.coordinator.time.monotonic", lambda: clock[0]
    )
    coordinator, left, right, _, _ = build()
    try:
        coordinator.connect()
        coordinator.enable()
        left.auto_apply_holds = right.auto_apply_holds = False
        coordinator.hold()
        clock[0] += 0.201
        with pytest.raises(TimeoutError, match="was not applied"):
            coordinator.refresh_states()
        assert left.stopped and right.stopped
    finally:
        coordinator.close()


@pytest.mark.parametrize("side", [0, 1])
@pytest.mark.parametrize("joint", range(7))
def test_takeover_checks_every_joint_of_both_arms(side, joint):
    coordinator, left, right, ll, rl = build()
    leaders = (ll, rl)
    try:
        coordinator.connect()
        leaders[side].value[joint] += np.deg2rad(30.1)
        coordinator.enable()
        for _ in range(3):
            assert not coordinator.alignment_once()
        assert not left.commands and not right.commands
        alignment = coordinator.alignment[("left", "right")[side]]
        assert alignment["blocking_reasons"] == ["joint_error_ge_30deg"]
        assert alignment["blocked_joints_1based"] == [joint + 1]
        assert len(left.holds) >= 4 and len(right.holds) >= 4
        leaders[side].value[joint] -= np.deg2rad(0.2)
        assert coordinator.alignment_once()
        assert left.commands[-1]["pair_sequence"] == right.commands[-1]["pair_sequence"]
    finally:
        coordinator.close()


@pytest.mark.parametrize("side", [0, 1])
@pytest.mark.parametrize("closure", [0.0, 1.0])
@pytest.mark.parametrize("wait_for_joint", [False, True])
def test_takeover_ignores_hand_opening_but_commands_latest_width(
    side, closure, wait_for_joint
):
    coordinator, left, right, ll, rl = build()
    leader = (ll, rl)[side]
    try:
        coordinator.connect()
        leader.value[7] = closure
        if wait_for_joint:
            leader.value[0] += np.deg2rad(31)
        coordinator.enable()
        if wait_for_joint:
            assert not coordinator.alignment_once()
            assert not left.commands and not right.commands
            leader.value[0] -= np.deg2rad(31)
            assert coordinator.alignment_once()
        else:
            assert coordinator.mode is TeleopMode.ACTIVE
            coordinator.command_once()
        alignment = coordinator.alignment[("left", "right")[side]]
        assert abs(alignment["gripper_error_mm"]) > 5.0
        assert alignment["blocking_reasons"] == []
        assert alignment["gripper_target_mm"] == pytest.approx(80.0 * (1 - closure))
        assert alignment["gripper_actual_mm"] == pytest.approx((60.0, 20.0)[side])
        assert alignment["hold_ready"]
        assert (left, right)[side].commands[-1]["gripper_width"] == pytest.approx(
            0.08 * (1 - closure)
        )
    finally:
        coordinator.close()


def test_alignment_requires_simultaneous_readiness_and_hold_cancels():
    coordinator, left, right, ll, rl = build()
    try:
        coordinator.connect()
        rl.value[0] += 0.8
        coordinator.enable()
        assert not coordinator.alignment_once()
        # Left becoming misaligned as right aligns must not allow takeover.
        ll.value[0] += 0.8
        rl.value[0] -= 0.8
        assert not coordinator.alignment_once()
        coordinator.hold()
        ll.value[0] -= 0.8
        assert coordinator.mode is TeleopMode.HOLDING
        assert not left.commands and not right.commands
        coordinator.enable()
        assert coordinator.mode is TeleopMode.ACTIVE
        coordinator.command_once()
        coordinator.hold()
        rl.value[0] += 0.8
        coordinator.enable()
        assert coordinator.mode is TeleopMode.ALIGNING
        coordinator.stop()
        assert coordinator.mode is TeleopMode.STOPPED
        assert left.stopped and right.stopped
    finally:
        coordinator.close()


def test_stale_leader_during_alignment_keeps_hold_heartbeats(monkeypatch):
    coordinator, left, right, ll, _ = build()
    try:
        coordinator.connect()
        ll.value[0] += 0.8
        coordinator.enable()
        original = ll.read
        monkeypatch.setattr(
            ll, "read", lambda: (_ for _ in ()).throw(RuntimeError("stale sample"))
        )
        for _ in range(3):
            assert not coordinator.alignment_once()
        assert "stale sample" in coordinator.alignment["gello_error"]
        assert not left.commands and not right.commands
        assert not left.stopped and not right.stopped
        monkeypatch.setattr(ll, "read", original)
        ll.value[0] -= 0.8
        assert coordinator.alignment_once()
    finally:
        coordinator.close()


def test_clipped_leader_does_not_pass_alignment():
    coordinator, left, right, ll, _ = build()
    try:
        coordinator.connect()
        ll.last_clipped_joints = (4,)
        coordinator.enable()
        assert not coordinator.alignment_once()
        assert coordinator.alignment["left"]["clipped_joints"] == [4]
        assert coordinator.alignment["left"]["blocking_reasons"] == ["clipped_joints"]
        assert not left.commands and not right.commands
    finally:
        coordinator.close()


def test_follower_fault_while_aligning_stops_both():
    coordinator, left, right, ll, _ = build()
    try:
        coordinator.connect()
        ll.value[0] += 0.8
        coordinator.enable()
        right.fault_code = 3
        with pytest.raises(RuntimeError, match="right daemon fault"):
            coordinator.alignment_once()
        assert left.stopped and right.stopped
        assert not left.commands and not right.commands
    finally:
        coordinator.close()


@pytest.mark.parametrize("sign", [-1, 1])
def test_exactly_30_degrees_waits_until_strictly_below(sign):
    coordinator, left, right, ll, _ = build()
    try:
        coordinator.connect()
        ll.value[0] = sign * np.pi / 6.0
        coordinator.enable()
        assert coordinator.mode is TeleopMode.ALIGNING
        assert not coordinator.alignment_once()
        assert not left.commands and not right.commands
        ll.value[0] = sign * np.deg2rad(29.999)
        assert coordinator.alignment_once()
        assert coordinator.mode is TeleopMode.ACTIVE
    finally:
        coordinator.close()


def test_alignment_diagnoses_hold_readiness_without_moving_followers():
    coordinator, left, right, _, _ = build()
    try:
        coordinator.connect()
        right.auto_apply_holds = False
        right.hold_ready = False
        coordinator.enable()
        assert not coordinator.alignment_once()
        alignment = coordinator.alignment["right"]
        assert "daemon_hold_not_ready" in alignment["blocking_reasons"]
        assert not alignment["hold_ready"]
        assert not alignment["blocked_joints_1based"]
        assert alignment["gripper_error_mm"] == 0.0
        assert not left.commands and not right.commands
        right.auto_apply_holds = True
        assert coordinator.alignment_once()
        assert coordinator.alignment["right"]["blocking_reasons"] == []
    finally:
        coordinator.close()


def test_quit_waits_for_home_then_both_hands_and_hold(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr(
        "dual_franka_gello.coordinator.time.monotonic", lambda: clock[0]
    )
    coordinator, left, right = build_home()
    try:
        coordinator.connect()
        coordinator.startup_home_complete = True
        coordinator.mode = TeleopMode.ACTIVE
        left.q[0] += 0.15
        right.q[0] -= 0.12
        left.gripper_width = right.gripper_width = 0.02
        # Hold/open/return must not depend on an available/aligned leader.
        monkeypatch.setattr(
            coordinator, "read_leaders", lambda: pytest.fail("leader read on exit")
        )
        coordinator.request_exit()
        assert coordinator.mode is TeleopMode.HOME_PENDING
        assert not left.stopped and not right.stopped
        for _ in range(800):
            clock[0] += 0.01
            done = coordinator.home_once()
            for client in (left, right):
                if client.commands:
                    client.q = np.array(client.commands[-1]["q_target"])
            if coordinator.mode is TeleopMode.HOMING:
                assert left.gripper_width == right.gripper_width == 0.02
            if done:
                break
            assert not left.stopped and not right.stopped
        assert coordinator.mode is TeleopMode.STOPPED
        assert left.stopped and right.stopped
        assert left.gripper_width == right.gripper_width == 0.08
        assert left.q == pytest.approx(HOME)
        assert right.q == pytest.approx(HOME)
        for client in (left, right):
            profiles = [c["motion_profile"] for c in client.commands]
            assert profiles.index("home_open") > profiles.index("home")
            assert "teleop" not in profiles
    finally:
        coordinator.close()


def test_home_waits_for_both_open_then_hold_ack(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr(
        "dual_franka_gello.coordinator.time.monotonic", lambda: clock[0]
    )
    coordinator, left, right = build_home()
    try:
        coordinator.connect()
        coordinator.start_home()
        while coordinator.mode is TeleopMode.HOMING:
            clock[0] += 0.01
            coordinator.home_once()
        assert coordinator.mode is TeleopMode.OPENING
        original = right.command

        def lagging_hand(*args, **kwargs):
            result = original(*args, **kwargs)
            right.gripper_width = 0.02
            return result

        monkeypatch.setattr(right, "command", lagging_hand)
        right.gripper_width = 0.02
        for _ in range(10):
            clock[0] += 0.01
            assert not coordinator.home_once()
            assert not coordinator.startup_home_complete
        right.gripper_width = 0.08
        right.auto_apply_holds = False
        assert not coordinator.home_once()
        assert coordinator.mode is TeleopMode.HOME_SETTLING
        clock[0] += 0.01
        assert not coordinator.home_once()
        right.auto_apply_holds = True
        clock[0] += 0.01
        assert coordinator.home_once()
        assert coordinator.startup_home_complete
    finally:
        coordinator.close()


def test_enter_pause_resume_uses_same_30_degree_alignment():
    from dual_franka_gello.operator_controls import handle_control_key

    coordinator, left, right, ll, rr = build()
    try:
        coordinator.connect()
        assert handle_control_key(coordinator, "\n")
        assert coordinator.mode is TeleopMode.ACTIVE
        handle_control_key(coordinator, "p")
        assert coordinator.mode is TeleopMode.HOLDING
        ll.value[0] = left.q[0] + np.deg2rad(31)
        handle_control_key(coordinator, "\n")
        assert coordinator.mode is TeleopMode.ALIGNING
        assert not coordinator.alignment_once()
        assert not left.commands and not right.commands
        ll.value[0] = left.q[0] + np.deg2rad(29)
        assert coordinator.alignment_once()
        assert coordinator.mode is TeleopMode.ACTIVE
        assert len(left.commands) == len(right.commands) == 1
    finally:
        coordinator.close()


def test_e_only_requests_home_and_enter_cannot_skip_it():
    from dual_franka_gello.operator_controls import handle_control_key

    coordinator, left, right = build_home()
    try:
        coordinator.connect()
        handle_control_key(coordinator, "\n")
        assert coordinator.mode is TeleopMode.HOLDING
        handle_control_key(coordinator, "e")
        assert coordinator.mode is TeleopMode.HOME_PENDING
        handle_control_key(coordinator, "\n")
        assert coordinator.mode is TeleopMode.HOME_PENDING
        assert not left.commands and not right.commands
        handle_control_key(coordinator, "q")
        assert coordinator.exit_after_home
        assert not left.stopped and not right.stopped
    finally:
        coordinator.close()


def test_fault_during_exit_stops_without_continuing_home():
    coordinator, left, right = build_home()
    try:
        coordinator.connect()
        coordinator.request_exit()
        right.fault_code = 2
        with pytest.raises(RuntimeError, match="right daemon fault"):
            coordinator.home_once()
        assert left.stopped and right.stopped
        assert not left.commands and not right.commands
    finally:
        coordinator.close()
