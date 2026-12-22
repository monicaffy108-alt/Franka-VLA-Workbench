# Copyright 2026 The RPent Authors. Apache-2.0.
"""Station DROID normalized-velocity mapping, independent of Cartesian planning."""

from __future__ import annotations

from typing import Any

import numpy as np

CONTRACT_ID = "droid_measured_anchor_binary_gripper_v4"
POLICY_HZ = 15.0
PREDICTION_STEPS = 15
MAX_EXECUTION_STEPS = PREDICTION_STEPS
DEFAULT_EXECUTION_STEPS = 8
REFERENCE_VELOCITY_RAD_S = 3.0


class DroidActionAdapter:
    """Decode each DROID action relative to measured joints without hardware IO."""

    def __init__(
        self, settings: dict[str, Any], bridge: dict[str, Any], *, control_hz: float
    ) -> None:
        if settings.get("contract_id", CONTRACT_ID) != CONTRACT_ID:
            raise ValueError("Unsupported DROID action contract")
        self.frequency_hz = float(settings.get("frequency_hz", POLICY_HZ))
        if self.frequency_hz != POLICY_HZ:
            raise ValueError("DROID policy actions must remain at 15 Hz")
        self.command_hz = float(control_hz)
        if not np.isfinite(self.command_hz) or not 15 <= self.command_hz <= 100:
            raise ValueError("RoboLab bridge command frequency must be in [15, 100] Hz")
        self.execution_horizon = settings.get(
            "execution_horizon", DEFAULT_EXECUTION_STEPS
        )
        if type(self.execution_horizon) is not int or not (
            1 <= self.execution_horizon <= MAX_EXECUTION_STEPS
        ):
            raise ValueError("DROID execution_horizon must be an integer in 1..15")
        self.max_velocity = np.asarray(bridge["max_velocity"], dtype=float)
        if (
            self.max_velocity.shape != (7,)
            or not np.isfinite(self.max_velocity).all()
            or np.any(self.max_velocity <= 0)
        ):
            raise ValueError("DROID requires seven positive finite max_velocity values")
        self.velocity_scale = np.full(7, REFERENCE_VELOCITY_RAD_S)
        self.delta_limit = self.velocity_scale / self.frequency_hz
        lead = settings.get("reference_lead_rad", 0.05)
        if isinstance(lead, bool) or not np.isfinite(lead) or not 0 < lead <= 0.05:
            raise ValueError("DROID reference_lead_rad must be in (0, 0.05]")
        tracking = np.asarray(bridge["max_tracking_error"], dtype=float)
        if (
            tracking.shape != (7,)
            or not np.isfinite(tracking).all()
            or np.any(tracking <= 0)
        ):
            raise ValueError(
                "DROID requires seven positive finite max_tracking_error values"
            )
        self.reference_lead_rad = float(lead)
        self.lead_limits = np.minimum(tracking, lead)
        wait = settings.get("policy_wait_timeout_s", 5.0)
        if isinstance(wait, bool) or not np.isfinite(wait) or not 0 < wait <= 30:
            raise ValueError("DROID policy_wait_timeout_s must be in (0, 30]")
        self.policy_wait_timeout_s = float(wait)
        self.lower = np.asarray(bridge["joint_lower"], dtype=float)
        self.upper = np.asarray(bridge["joint_upper"], dtype=float)
        if (
            self.lower.shape != (7,)
            or self.upper.shape != (7,)
            or not np.isfinite(self.lower).all()
            or not np.isfinite(self.upper).all()
            or np.any(self.lower >= self.upper)
        ):
            raise ValueError("DROID requires ordered finite joint limits")
        self.gripper_max_width = float(bridge["gripper_max_width"])
        if not np.isfinite(self.gripper_max_width) or self.gripper_max_width <= 0:
            raise ValueError("DROID requires positive finite gripper_max_width")

    def targets(self, action: Any, measured_q: Any) -> tuple[np.ndarray, float]:
        """Bind one new action to its measured joints; never accumulate old targets.

        The live executor samples measurements at each policy step, not once per
        chunk. Zero joint actions target measured position, not a stop command.
        """
        row = np.asarray(action, dtype=float)
        q = np.asarray(measured_q, dtype=float)
        if row.shape != (8,) or not np.isfinite(row).all():
            raise ValueError("DROID action must be finite [8]")
        if q.shape != (7,) or not np.isfinite(q).all():
            raise ValueError("DROID measured joints must be finite [7]")
        target = np.clip(
            q + np.clip(row[:7], -1, 1) * self.delta_limit,
            q - self.lead_limits,
            q + self.lead_limits,
        )
        if np.any(target < self.lower) or np.any(target > self.upper):
            raise ValueError("DROID bounded target violates joint limits")
        # Official DROID example binarizes actions, but observations stay continuous.
        width = 0.0 if row[7] > 0.5 else self.gripper_max_width
        return target, width

    def metadata(self) -> dict[str, Any]:
        """Expose the local adapter contract separately from remote policy identity."""
        return {
            "contract_id": CONTRACT_ID,
            "embodiment": "droid",
            "frequency_hz": self.frequency_hz,
            "bridge_command_hz": self.command_hz,
            "prediction_steps": PREDICTION_STEPS,
            "execution_horizon": self.execution_horizon,
            "reference_velocity_rad_s": REFERENCE_VELOCITY_RAD_S,
            "controller_velocity_limit_rad_s": self.max_velocity.tolist(),
            "delta_limit_rad": self.delta_limit.tolist(),
            "gripper": "binary_position_gt_0.5_closed_else_open",
            "reference_lead_rad": self.reference_lead_rad,
            "effective_lead_limits_rad": self.lead_limits.tolist(),
            "policy_wait_timeout_s": self.policy_wait_timeout_s,
            "target_reference": "bounded_measured_position_per_policy_step",
        }
