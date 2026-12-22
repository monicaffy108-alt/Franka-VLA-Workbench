# Copyright 2026 The RPent Authors. Apache-2.0.
"""Decode relative LIBERO OSC_POSE rows from a SmolVLA checkpoint."""

from __future__ import annotations

import numpy as np

# robosuite 1.4 relative OSC_POSE input/output scale. Use the corresponding
# simulator base axes as physical base axes; do not copy absolute sim poses.
OSC_TRANSLATION_M = 0.05
OSC_ROTATION_RAD = 0.5


def decode_libero_action(
    action: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, bool | None]:
    """Return translation in meters, base-frame axis-angle, and gripper intent."""
    row = np.asarray(action, dtype=float)
    if row.shape != (7,) or not np.isfinite(row).all():
        raise ValueError("Expected one finite LIBERO action of shape [7]")
    row = np.clip(row, -1, 1)
    return (
        row[:3] * OSC_TRANSLATION_M,
        row[3:6] * OSC_ROTATION_RAD,
        None if row[6] == 0 else bool(row[6] < 0),
    )
