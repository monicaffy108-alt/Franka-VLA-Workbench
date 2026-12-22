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

"""Fail-closed bimanual coordinator for two independent arm daemons."""

from __future__ import annotations

import enum
import logging
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from typing import Any, Protocol

import numpy as np

from .client import ArmClient
from .collision import CollisionFeedback
from .home import HomePath, home_joints

LOGGER = logging.getLogger(__name__)


class Leader(Protocol):
    """Minimal GELLO reader contract used by the coordinator."""

    def read(self) -> np.ndarray: ...

    def close(self) -> None: ...


class TeleopMode(enum.Enum):
    HOLDING = "holding"
    HOME_PENDING = "home_pending"
    HOMING = "homing"
    OPENING = "opening"
    HOME_SETTLING = "home_settling"
    ALIGNING = "aligning"
    ACTIVE = "active"
    STOPPED = "stopped"


@dataclass(frozen=True)
class CoordinatorConfig:
    """Cross-arm timing and safety limits."""

    rate_hz: float = 100.0
    state_max_age_s: float = 0.05
    gripper_max_age_s: float = 0.5
    command_ack_timeout_s: float = 0.2

    def __post_init__(self) -> None:
        if not 1.0 <= self.rate_hz <= 200.0:
            raise ValueError("rate_hz must be in [1, 200]")
        if not 0.0 < self.state_max_age_s <= 0.5:
            raise ValueError("state_max_age_s must be in (0, 0.5]")
        if not 0.0 < self.gripper_max_age_s <= 1.0:
            raise ValueError("gripper_max_age_s must be in (0, 1]")
        if not 0.01 <= self.command_ack_timeout_s <= 1.0:
            raise ValueError("command_ack_timeout_s must be in [0.01, 1.0]")


class DualTeleopCoordinator:
    """Pair commands and interlock faults across both arms."""

    def __init__(
        self,
        left_client: ArmClient,
        right_client: ArmClient,
        left_leader: Leader,
        right_leader: Leader,
        config: CoordinatorConfig,
        *,
        home_targets: tuple[list[float], list[float]] | None = None,
        collision: CollisionFeedback | None = None,
    ) -> None:
        self.collision = collision
        self.collision_pause_reason: str | None = None
        self._collision_next_warning_s = 0.0
        self.clients = (left_client, right_client)
        self.leaders = (left_leader, right_leader)
        self.config = config
        self.home_targets = (
            tuple(home_joints(q) for q in home_targets)
            if home_targets is not None
            else None
        )
        self.startup_home_complete = home_targets is None
        self.home_paths: tuple[HomePath, HomePath] | None = None
        self.exit_after_home = False
        self._opening_started_at = 0.0
        self.mode = TeleopMode.HOLDING
        self.alignment: dict[str, Any] = {}
        self.pair_sequence = 0
        self.states: tuple[dict[str, Any], dict[str, Any]] | None = None
        self._hold_pair_sequence: int | None = None
        self._hold_started_at: float | None = None
        self._pending_pairs: deque[tuple[int, float]] = deque()
        self._executor = ThreadPoolExecutor(
            max_workers=4, thread_name_prefix="dual-teleop"
        )

    def connect(self) -> tuple[dict[str, Any], dict[str, Any]]:
        results = self._parallel(self.clients[0].claim, self.clients[1].claim)
        self.states = (results[0], results[1])
        self._validate_states(self.states)
        self.hold()
        return self.refresh_states()

    def read_leaders(self) -> tuple[np.ndarray, np.ndarray]:
        left, right = self._parallel(self.leaders[0].read, self.leaders[1].read)
        values = (np.asarray(left, dtype=float), np.asarray(right, dtype=float))
        for value in values:
            if value.shape != (8,) or not np.isfinite(value).all():
                raise RuntimeError("GELLO reading must contain eight finite values")
        return values

    @staticmethod
    def _read_state(client: ArmClient) -> dict[str, Any]:
        # Ages describe the daemon's reply, not the eventual paired observation.
        # Subtract them from request START for a conservative sample timestamp;
        # transport and peer waits can only make a sample older, never newer.
        requested_at = time.monotonic()
        state = dict(client.state())
        state["state_sample_mono_s"] = requested_at - float(state["state_age_s"])
        state["gripper_sample_mono_s"] = requested_at - float(state["gripper_age_s"])
        return state

    def refresh_states(self) -> tuple[dict[str, Any], dict[str, Any]]:
        states = self._parallel(
            lambda: self._read_state(self.clients[0]),
            lambda: self._read_state(self.clients[1]),
        )
        result = (states[0], states[1])
        self._validate_states(result)
        self.states = result
        self._check_pending_pairs(result)
        self._check_hold_settled(result)
        if self.collision is not None:
            self.collision.observe(result)
        return result

    def check_collision(self, *, rearm: bool = False) -> bool:
        """Pause via the existing paired HOLD; no daemon protocol or mode change."""
        if self.collision is None or self.mode is TeleopMode.STOPPED:
            return True
        reason = self.collision.reason(rearm=rearm)
        if reason is None:
            if rearm:
                self.collision_pause_reason = None
            return True
        if self.mode is not TeleopMode.HOLDING or self.exit_after_home:
            self.pause()
        if (
            self.collision_pause_reason != reason
            and time.monotonic() >= self._collision_next_warning_s
        ):
            self._collision_next_warning_s = time.monotonic() + 1.0
            LOGGER.warning(
                "COLLISION PAUSED: %s; clear the condition, then e=home/open or Enter=align/track",
                reason,
            )
        self.collision_pause_reason = reason
        return False

    def alignment_error(
        self, leaders: tuple[np.ndarray, np.ndarray]
    ) -> tuple[float, float]:
        if self.states is None:
            raise RuntimeError("coordinator is not connected")
        return tuple(
            float(np.max(np.abs(leader[:7] - np.asarray(state["q"], dtype=float))))
            for leader, state in zip(leaders, self.states)
        )

    def _alignment_status(
        self, leaders: tuple[np.ndarray, np.ndarray]
    ) -> dict[str, Any]:
        # Gripper opening errors are diagnostic only; takeover checks arm alignment.
        joint_errors = [
            leader[:7] - np.asarray(state["q"], dtype=float)
            for leader, state in zip(leaders, self.states)
        ]
        widths = [
            float(state["gripper_max_width"]) * (1.0 - float(leader[7]))
            - float(state["gripper_width"])
            for leader, state in zip(leaders, self.states)
        ]
        sides = {}
        for side, error, width, leader, state in zip(
            ("left", "right"), joint_errors, widths, self.leaders, self.states
        ):
            clipped = list(getattr(leader, "last_clipped_joints", ()))
            blocking_reasons = []
            if self._hold_started_at is not None:
                blocking_reasons.append("hold_settle_pending")
            if not state.get("hold_ready"):
                blocking_reasons.append("daemon_hold_not_ready")
            if clipped:
                blocking_reasons.append("clipped_joints")
            if not np.max(np.abs(error)) < np.pi / 6.0:
                blocking_reasons.append("joint_error_ge_30deg")
            sides[side] = {
                "joint_error_deg": np.degrees(error).round(2).tolist(),
                "max_joint_error_rad": float(np.max(np.abs(error))),
                "gripper_error_mm": round(width * 1000.0, 2),
                "gripper_target_mm": round(
                    (width + float(state["gripper_width"])) * 1000.0, 2
                ),
                "gripper_actual_mm": round(float(state["gripper_width"]) * 1000.0, 2),
                "hold_ready": bool(state.get("hold_ready")),
                "blocked_joints_1based": (
                    np.flatnonzero(~(np.abs(error) < np.pi / 6.0)) + 1
                ).tolist(),
                "clipped_joints": clipped,
                "blocking_reasons": blocking_reasons,
                "ready": not blocking_reasons,
            }
        return {"ready": all(s["ready"] for s in sides.values()), **sides}

    def enable(
        self, leaders: tuple[np.ndarray, np.ndarray] | None = None
    ) -> tuple[float, float]:
        """Request takeover; hold and wait when either leader is not aligned."""
        if not self.startup_home_complete:
            raise RuntimeError("complete startup home before GELLO takeover")
        if self.mode not in (TeleopMode.HOLDING, TeleopMode.ALIGNING):
            raise RuntimeError("takeover requires a held or aligning session")
        # Request first, so a temporarily stale GELLO still leaves takeover pending.
        self.mode = TeleopMode.ALIGNING
        self.refresh_states()
        if not self.check_collision(rearm=True):
            raise RuntimeError(f"collision monitor: {self.collision_pause_reason}")
        try:
            leaders = leaders or self.read_leaders()
        except RuntimeError as exc:
            self.alignment = {"ready": False, "gello_error": str(exc)}
            raise
        self.alignment = self._alignment_status(leaders)
        errors = self.alignment_error(leaders)
        if self.alignment["ready"]:
            self._hold_pair_sequence = None
            self.mode = TeleopMode.ACTIVE
        return errors

    def alignment_once(self) -> bool:
        """Keep both followers held until both leaders meet prealignment bounds."""
        if self.mode is not TeleopMode.ALIGNING:
            raise RuntimeError("takeover alignment is not pending")
        self.hold()
        self.mode = TeleopMode.ALIGNING
        # Observe completion of the hold heartbeat before evaluating takeover.
        self.refresh_states()
        try:
            leaders = self.read_leaders()
        except RuntimeError as exc:
            self.alignment = {"ready": False, "gello_error": str(exc)}
            return False
        self.alignment = self._alignment_status(leaders)
        if not self.alignment["ready"]:
            return False
        if not self.check_collision():
            return False
        self._hold_pair_sequence = None
        self.mode = TeleopMode.ACTIVE
        # Send the sample that passed alignment, rather than reading another one.
        self.command_once(leaders)
        return self.mode is TeleopMode.ACTIVE

    @property
    def returning_home(self) -> bool:
        return self.mode in (
            TeleopMode.HOME_PENDING,
            TeleopMode.HOMING,
            TeleopMode.OPENING,
            TeleopMode.HOME_SETTLING,
        )

    def request_home(self, *, exit_after: bool = False) -> None:
        """Hold first, then return/open without depending on GELLO readings."""
        if self.mode is TeleopMode.STOPPED:
            return
        if self.home_targets is None:
            raise RuntimeError("return home requires configured arm_home")
        if self.collision is not None:
            self.refresh_states()
            if not self.check_collision(rearm=True):
                return
        self.exit_after_home = self.exit_after_home or exit_after
        if self.returning_home:
            return
        self.hold()
        self.mode = TeleopMode.HOME_PENDING

    def request_exit(self) -> None:
        """Normal quit returns home; fault/interrupt cleanup still uses stop()."""
        if self.home_targets is None:
            self.stop()
        else:
            self.request_home(exit_after=True)

    def pause(self) -> None:
        self.hold()
        self.exit_after_home = False

    def start_home(self) -> float:
        """Start both RoboLab home paths from measured positions after hold."""
        if self.mode is not TeleopMode.HOLDING or self.home_targets is None:
            raise RuntimeError("startup home requires HOLDING and configured arm_home")
        states = self.refresh_states()
        if not all(
            state.get("home_profile_version") == 1 and state.get("home_open_supported")
            for state in states
        ):
            raise RuntimeError("rebuild and restart both daemons for the home profile")
        if self._hold_started_at is not None or not all(
            state.get("hold_ready") for state in states
        ):
            raise RuntimeError("both arm daemons must report hold_ready before home")
        now = time.monotonic()
        self.home_paths = tuple(
            HomePath(state["q"], goal, now)
            for state, goal in zip(states, self.home_targets)
        )
        self.startup_home_complete = False
        self._hold_pair_sequence = None
        self.mode = TeleopMode.HOMING
        return max(path.duration for path in self.home_paths)

    def home_once(self) -> bool:
        """Advance return/open/final HOLD without GELLO; report completion once ready."""
        if not self.returning_home:
            raise RuntimeError("return home is not active")
        try:
            if not self.check_collision():
                return False
            if self.mode in (TeleopMode.HOME_PENDING, TeleopMode.HOME_SETTLING):
                phase = self.mode
                self.hold()
                states = self.refresh_states()
                if not self.check_collision():
                    return False
                if self._hold_started_at is None and all(
                    s.get("hold_ready") for s in states
                ):
                    if phase is TeleopMode.HOME_PENDING:
                        self.start_home()
                    else:
                        self.startup_home_complete = True
                        if self.exit_after_home:
                            self.stop()
                        return True
                else:
                    self.mode = phase
                return False
            states = self.refresh_states()
            if not self.check_collision():
                return False
            if self.mode is TeleopMode.OPENING:
                opened = all(
                    abs(float(s["gripper_width"]) - float(s["gripper_open_width"]))
                    <= float(s["gripper_command_deadband"])
                    and not s.get("gripper_is_grasped", False)
                    for s in states
                )
                if opened:
                    self.hold()
                    self.mode = TeleopMode.HOME_SETTLING
                    return False
                if time.monotonic() - self._opening_started_at > 10.0:
                    raise TimeoutError("both Hands did not open at home within 10 s")
                self._send_targets(
                    self.home_targets,
                    tuple(float(s["gripper_open_width"]) for s in states),
                    states,
                    motion_profile="home_open",
                )
                return False
            if self.home_paths is None:
                raise RuntimeError("home path is missing")
            now = time.monotonic()
            targets = tuple(path.sample(now) for path in self.home_paths)
            complete = []
            for side, path, state in zip(("left", "right"), self.home_paths, states):
                error = float(np.max(np.abs(np.asarray(state["q"]) - path.goal)))
                speed = float(np.max(np.abs(state["dq"])))
                if now - path.started > path.duration + 10 and (
                    error > 0.05 or speed > 0.01
                ):
                    raise RuntimeError(
                        f"{side} startup home failed to settle: "
                        f"error={error:.5f}rad speed={speed:.5f}rad/s"
                    )
                complete.append(
                    now - path.started >= path.duration
                    and error <= 0.05
                    and speed <= 0.01
                )
            if all(complete):
                self.mode = TeleopMode.OPENING
                self._opening_started_at = now
                self._send_targets(
                    self.home_targets,
                    tuple(float(s["gripper_open_width"]) for s in states),
                    states,
                    motion_profile="home_open",
                )
                return False
            self._send_targets(
                targets,
                tuple(state["gripper_width"] for state in states),
                states,
                motion_profile="home",
            )
            return False
        except Exception:
            self.stop()
            raise

    def hold(self) -> None:
        """Send a HOLD heartbeat; subsequent ticks wait for physical settling."""
        if self.mode is TeleopMode.STOPPED:
            return
        states = self.refresh_states()
        self.pair_sequence += 1
        pair_sequence = self.pair_sequence
        try:
            self._parallel(
                lambda: self.clients[0].hold(
                    state_sequence=int(states[0]["state_sequence"]),
                    pair_sequence=pair_sequence,
                ),
                lambda: self.clients[1].hold(
                    state_sequence=int(states[1]["state_sequence"]),
                    pair_sequence=pair_sequence,
                ),
            )
            now = time.monotonic()
            self._pending_pairs.append((pair_sequence, now))
            if self._hold_pair_sequence is None:
                self._hold_pair_sequence = pair_sequence
                self._hold_started_at = now
            self.mode = TeleopMode.HOLDING
            self.home_paths = None
        except Exception:
            self.stop()
            raise

    def command_once(
        self, leaders: tuple[np.ndarray, np.ndarray] | None = None
    ) -> tuple[dict[str, Any], dict[str, Any]]:
        if self.mode is not TeleopMode.ACTIVE:
            raise RuntimeError("teleoperation is not active")
        try:
            leaders = leaders or self.read_leaders()
            states = self.refresh_states()
            widths = tuple(
                float(state["gripper_max_width"])
                * (1.0 - float(np.clip(leader[7], 0.0, 1.0)))
                for leader, state in zip(leaders, states)
            )
            return self._send_targets(
                tuple(leader[:7] for leader in leaders), widths, states
            )
        except Exception:
            self.stop()
            raise

    def _send_targets(
        self,
        targets: tuple[np.ndarray, np.ndarray],
        widths: tuple[float, float],
        states: tuple[dict[str, Any], dict[str, Any]],
        *,
        motion_profile: str = "teleop",
    ) -> tuple[dict[str, Any], dict[str, Any]]:
        if not self.check_collision():
            return states
        self.pair_sequence += 1
        pair_sequence = self.pair_sequence
        # Preserve the existing client contract for simulator teleoperation.
        profile = (
            {"motion_profile": motion_profile} if motion_profile != "teleop" else {}
        )
        acknowledgements = self._parallel(
            lambda: self.clients[0].command(
                targets[0].tolist(),
                widths[0],
                state_sequence=int(states[0]["state_sequence"]),
                pair_sequence=pair_sequence,
                **profile,
            ),
            lambda: self.clients[1].command(
                targets[1].tolist(),
                widths[1],
                state_sequence=int(states[1]["state_sequence"]),
                pair_sequence=pair_sequence,
                **profile,
            ),
        )
        self._pending_pairs.append((pair_sequence, time.monotonic()))
        return acknowledgements[0], acknowledgements[1]

    def _check_pending_pairs(
        self, states: tuple[dict[str, Any], dict[str, Any]]
    ) -> None:
        if not self._pending_pairs:
            return
        applied_pair_sequence = min(
            int(state.get("applied_pair_sequence", 0)) for state in states
        )
        while (
            self._pending_pairs and self._pending_pairs[0][0] <= applied_pair_sequence
        ):
            self._pending_pairs.popleft()
        if not self._pending_pairs:
            return
        pair_sequence, enqueued_at = self._pending_pairs[0]
        if time.monotonic() - enqueued_at <= self.config.command_ack_timeout_s:
            return
        self.stop()
        raise TimeoutError(
            f"paired command {pair_sequence} was not applied by both daemons in "
            f"{self.config.command_ack_timeout_s:.3f}s"
        )

    def _check_hold_settled(
        self, states: tuple[dict[str, Any], dict[str, Any]]
    ) -> None:
        if self._hold_started_at is None:
            return
        if all(
            state.get("hold_ready")
            and int(state.get("applied_pair_sequence", 0)) >= self._hold_pair_sequence
            for state in states
        ):
            self._hold_started_at = None
            return
        if time.monotonic() - self._hold_started_at > 10.0:
            self.stop()
            raise TimeoutError("arms/grippers did not enter hold within 10 s")

    def run(self) -> None:
        period = 1.0 / self.config.rate_hz
        deadline = time.monotonic()
        while self.mode is not TeleopMode.STOPPED:
            self.check_collision()
            if self.returning_home:
                self.home_once()
            elif self.mode is TeleopMode.ALIGNING:
                self.alignment_once()
            elif self.mode is TeleopMode.ACTIVE:
                self.command_once()
            else:
                self.read_leaders()
                self.hold()
            deadline += period
            now = time.monotonic()
            if deadline < now:
                deadline = now
            time.sleep(max(0.0, deadline - time.monotonic()))

    def stop(self) -> None:
        if self.mode is TeleopMode.STOPPED:
            return
        self.mode = TeleopMode.STOPPED
        self._parallel_best_effort(self.clients[0].stop, self.clients[1].stop)

    def close(self) -> None:
        self.stop()
        for leader in self.leaders:
            try:
                leader.close()
            except Exception:
                LOGGER.exception("failed to close GELLO reader")
        self._executor.shutdown(wait=True)
        if self.collision is not None:
            self.collision.close()

    def _validate_states(self, states: tuple[dict[str, Any], dict[str, Any]]) -> None:
        for side, state in zip(("left", "right"), states):
            if (
                int(state.get("fault_code", 0)) != 0
                or state.get("stopping")
                or state.get("stopped")
            ):
                self.stop()
                raise RuntimeError(f"{side} daemon fault: {state.get('fault')}")
            if not state.get("ready"):
                raise RuntimeError(f"{side} daemon is not ready")
            arm_age = float(state.get("state_age_s", 1e9))
            if arm_age > self.config.state_max_age_s:
                detected_at = time.monotonic()
                # Capture the failing reply before paired shutdown changes state.
                diagnostics = {
                    key: state[key]
                    for key in (
                        "state_sequence",
                        "callback_count",
                        "callback_gap_count",
                        "max_callback_gap_s",
                        "last_callback_enter_mono_s",
                        "max_host_callback_gap_s",
                        "max_callback_work_s",
                        "control_exception_mono_s",
                        "control_command_success_rate",
                    )
                    if key in state
                }
                self.stop()
                raise RuntimeError(
                    f"{side} arm state is stale: age={arm_age:.6f}s "
                    f"limit={self.config.state_max_age_s:.6f}s "
                    f"detected_mono_s={detected_at:.6f} diagnostics={diagnostics}"
                )
            gripper_age = float(state.get("gripper_age_s", 1e9))
            if gripper_age > self.config.gripper_max_age_s:
                dispatch_age = state.get("gripper_dispatch_age_s")
                detail = (
                    f", dispatcher_age={float(dispatch_age):.3f}s"
                    if dispatch_age is not None
                    else ""
                )
                self.stop()
                raise RuntimeError(
                    f"{side} gripper state is stale: age={gripper_age:.3f}s "
                    f"limit={self.config.gripper_max_age_s:.3f}s{detail}"
                )

    def _parallel(self, left: Any, right: Any) -> tuple[Any, Any]:
        futures = (self._executor.submit(left), self._executor.submit(right))
        return futures[0].result(), futures[1].result()

    def _parallel_best_effort(self, left: Any, right: Any) -> None:
        futures = (self._executor.submit(left), self._executor.submit(right))
        for future in futures:
            try:
                future.result()
            except Exception:
                LOGGER.exception("best-effort paired operation failed")
