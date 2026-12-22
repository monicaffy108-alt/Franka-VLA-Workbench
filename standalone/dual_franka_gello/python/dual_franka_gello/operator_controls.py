# Copyright 2026 The RPent Authors.
# SPDX-License-Identifier: Apache-2.0
"""Keyboard actions shared by hardware and MuJoCo sessions."""

from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from .session_timer import SessionTimer

from .coordinator import DualTeleopCoordinator, TeleopMode


def handle_control_key(
    coordinator: DualTeleopCoordinator, command: str, timer: SessionTimer | None = None
) -> bool:
    """Handle motion/lifecycle keys; leave status and preview to the caller."""
    if command in {"q", "quit", "stop"}:
        coordinator.request_exit()
        if coordinator.collision_pause_reason:
            print(
                f"EXIT HOME BLOCKED: {coordinator.collision_pause_reason}; remaining paused.",
                flush=True,
            )
            return True
        print(
            "EXIT REQUESTED: returning home, then opening both Hands before exit.",
            flush=True,
        )
    elif command in {"p", "h", "pause", "hold"}:
        coordinator.pause()
        if timer is not None:
            timer.suspend()
        print(
            "PAUSED. Enter=wait for <30 deg alignment and resume; e=home; q=return and exit.",
            flush=True,
        )
    elif command in {"e", "home"}:
        coordinator.request_home()
        if coordinator.collision_pause_reason:
            print(
                f"HOME BLOCKED: {coordinator.collision_pause_reason}; remaining paused.",
                flush=True,
            )
            return True
        print(
            "HOMING: hold, return both arms, then open both Hands. p=cancel; q=return and exit.",
            flush=True,
        )
    elif command in {"", "\r", "\n", "enter", "enable"}:
        if coordinator.exit_after_home or coordinator.returning_home:
            print(
                "Wait for home and Hand opening to finish before tracking.", flush=True
            )
        elif coordinator.mode is TeleopMode.ACTIVE:
            print("Already ACTIVE; p=pause; e=home; q=return and exit.", flush=True)
        else:
            try:
                coordinator.enable()
            except RuntimeError as exc:
                if coordinator.mode is TeleopMode.STOPPED:
                    raise
                print(f"TRACKING WAITING/REFUSED: {exc}", flush=True)
            else:
                if timer is not None:
                    timer.resume()
                print(
                    "ACTIVE: both GELLOs aligned."
                    if coordinator.mode is TeleopMode.ACTIVE
                    else "WAITING FOR ALIGNMENT: each joint on both arms must be <30 deg; p=cancel.",
                    flush=True,
                )
    else:
        return False
    return True
