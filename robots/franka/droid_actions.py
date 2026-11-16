# Copyright 2026 The RPent Authors. Apache-2.0.
"""Station DROID normalized-velocity mapping, independent of Cartesian planning."""

from __future__ import annotations

from typing import Any

import numpy as np

CONTRACT_ID = "droid_normalized_joint_velocity_local_limits_v1"
POLICY_HZ = 15.0
PREDICTION_STEPS = 15
MAX_EXECUTION_STEPS = 8
REFERENCE_VELOCITY_RAD_S = 3.0


class DroidActionAdapter:
    """Convert bounded normalized velocity to a measured-state joint target."""

    def __init__(
        self, settings: dict[str, Any], bridge: dict[str, Any], *, control_hz: float
    ) -> None:
        if settings.get("contract_id", CONTRACT_ID) != CONTRACT_ID:
            raise ValueError("Unsupported DROID action contract")
        self.frequency_hz = float(settings.get("frequency_hz", POLICY_HZ))
        if self.frequency_hz != POLICY_HZ or control_hz != self.frequency_hz:
            raise ValueError("DROID policy and bridge execution must both use 15 Hz")
        self.execution_horizon = settings.get("execution_horizon", MAX_EXECUTION_STEPS)
        if type(self.execution_horizon) is not int or not (
            1 <= self.execution_horizon <= MAX_EXECUTION_STEPS
        ):
            raise ValueError("DROID execution_horizon must be an integer in 1..8")
        self.max_velocity = np.asarray(bridge["max_velocity"], dtype=float)
        if (
            self.max_velocity.shape != (7,)
            or not np.isfinite(self.max_velocity).all()
            or np.any(self.max_velocity <= 0)
        ):
            raise ValueError("DROID requires seven positive finite max_velocity values")
        self.velocity_limit = np.minimum(REFERENCE_VELOCITY_RAD_S, self.max_velocity)
        self.delta_limit = self.velocity_limit / self.frequency_hz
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
        """Map one action without integrating any previous target or moving hardware."""
        row = np.asarray(action, dtype=float)
        q = np.asarray(measured_q, dtype=float)
        if row.shape != (8,) or not np.isfinite(row).all():
            raise ValueError("DROID action must be finite [8]")
        if q.shape != (7,) or not np.isfinite(q).all():
            raise ValueError("DROID measured joints must be finite [7]")
        target = np.clip(
            q + np.clip(row[:7], -1, 1) * self.delta_limit, self.lower, self.upper
        )
        # Continuous position contract: 0=open, 1=closed. No binary threshold.
        width = (1.0 - float(np.clip(row[7], 0, 1))) * self.gripper_max_width
        return target, width

    def metadata(self) -> dict[str, Any]:
        """Expose the local adapter contract separately from remote policy identity."""
        return {
            "contract_id": CONTRACT_ID,
            "embodiment": "droid",
            "frequency_hz": self.frequency_hz,
            "prediction_steps": PREDICTION_STEPS,
            "execution_horizon": self.execution_horizon,
            "reference_velocity_rad_s": REFERENCE_VELOCITY_RAD_S,
            "velocity_limit_rad_s": self.velocity_limit.tolist(),
            "delta_limit_rad": self.delta_limit.tolist(),
            "gripper": "continuous_position_0_open_1_closed",
            "target_reference": "latest_measured_joints",
        }
