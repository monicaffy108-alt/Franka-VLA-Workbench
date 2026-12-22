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

"""Startup trajectory adapted from RoboLab pi05_demo/session.py HomePath."""

from __future__ import annotations

import numpy as np

from .gello import PANDA_JOINT_LOWER, PANDA_JOINT_UPPER


def home_joints(value: list[float] | np.ndarray) -> np.ndarray:
    """Validate an absolute Panda home pose without clipping it."""
    joints = np.asarray(value, dtype=float)
    if joints.shape != (7,) or not np.isfinite(joints).all():
        raise ValueError("arm_home must contain seven finite joint angles")
    if np.any(joints < PANDA_JOINT_LOWER) or np.any(joints > PANDA_JOINT_UPPER):
        raise ValueError("arm_home is outside Panda joint limits")
    return joints.copy()


class HomePath:
    """RoboLab quintic home: 0.5 rad/s, 0.8 rad/s², 3.0 rad/s³."""

    def __init__(self, start: np.ndarray, goal: np.ndarray, now: float) -> None:
        self.start = home_joints(start)
        self.goal = home_joints(goal)
        self.delta = self.goal - self.start
        distance = float(np.max(np.abs(self.delta)))
        self.duration = max(
            1.0,
            1.875 * distance / 0.5,
            np.sqrt(5.774 * distance / 0.8),
            (60 * distance / 3.0) ** (1 / 3),
        )
        self.started = self.last = float(now)

    def sample(self, now: float) -> np.ndarray:
        if not np.isfinite(now) or now < self.last:
            raise ValueError("invalid home clock")
        if now - self.last > 0.2:
            raise RuntimeError("home update gap exceeded 200 ms")
        self.last = now
        u = min(1.0, (now - self.started) / self.duration)
        return self.start + (10 * u**3 - 15 * u**4 + 6 * u**5) * self.delta
