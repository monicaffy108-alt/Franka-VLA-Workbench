# Copyright 2026 The RPent Authors.
# SPDX-License-Identifier: Apache-2.0
"""Optional session deadline shared by hardware and simulation entry points."""

from __future__ import annotations

import argparse
import math
import time
from typing import TYPE_CHECKING

from dual_franka_gello.coordinator import TeleopMode

if TYPE_CHECKING:
    from dual_franka_gello.coordinator import DualTeleopCoordinator


def positive_seconds(value: str) -> float:
    """Parse a finite positive duration before opening any devices."""
    try:
        seconds = float(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(
            "duration must be a finite positive number"
        ) from exc
    if not math.isfinite(seconds) or seconds <= 0:
        raise argparse.ArgumentTypeError("duration must be a finite positive number")
    return seconds


def add_stop_after_argument(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        "--stop-after-s",
        type=positive_seconds,
        metavar="SECONDS",
        help=(
            "pause after SECONDS from the ready loop, including home/alignment/hold "
            "(device setup excluded); after a pause Enter starts the same duration again"
        ),
    )


class SessionTimer:
    """Pause on each armed deadline, without interrupting an explicit quit."""

    def __init__(self, duration_s: float | None) -> None:
        self.duration_s = duration_s
        self.fired = False
        self.started_at = time.monotonic()
        self.deadline = None if duration_s is None else self.started_at + duration_s
        if self.deadline is not None:
            print(
                f"AUTO PAUSE armed: duration_s={duration_s:g} "
                f"started_mono_s={self.started_at:.6f} deadline_mono_s={self.deadline:.6f}; "
                "home/alignment/hold included",
                flush=True,
            )

    def suspend(self) -> None:
        """Stop counting while manually paused; retain the configured duration."""
        self.fired = True
        self.deadline = None

    def resume(self) -> None:
        """Arm a full new interval after pause, not on repeated Enter presses."""
        if not self.fired or self.duration_s is None:
            return
        self.fired = False
        self.started_at = time.monotonic()
        self.deadline = self.started_at + self.duration_s
        print(
            f"AUTO PAUSE rearmed: duration_s={self.duration_s:g} "
            f"started_mono_s={self.started_at:.6f} deadline_mono_s={self.deadline:.6f}; "
            "alignment time included",
            flush=True,
        )

    def pause_if_expired(self, coordinator: DualTeleopCoordinator) -> bool:
        now = time.monotonic()
        if self.fired or self.deadline is None or now < self.deadline:
            return False
        self.fired = True
        if coordinator.exit_after_home or coordinator.mode is TeleopMode.STOPPED:
            return False
        coordinator.pause()
        print(
            f"AUTO PAUSE: elapsed_s={now - self.started_at:.6f} "
            f"lateness_s={now - self.deadline:.6f} mode={coordinator.mode.value}; "
            "paused; e=home and open Hands; Enter=resume after alignment; q=return and exit",
            flush=True,
        )
        return True
