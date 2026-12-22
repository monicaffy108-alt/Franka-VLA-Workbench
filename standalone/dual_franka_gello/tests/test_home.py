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

"""Behavioral checks for the RoboLab startup home reference."""

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
from dual_franka_gello.home import HomePath, home_joints  # noqa: E402


def test_home_reference_is_smooth_and_respects_robolab_bounds():
    goal = np.array([0, -0.6283, 0, -2.5133, 0, 1.885, 0.7854])
    start = goal.copy()
    start[0] = 1.0
    path = HomePath(start, goal, 0.0)
    dt = 0.001
    times = np.arange(0.0, path.duration + dt, dt)
    samples = np.array([path.sample(t) for t in times])
    np.testing.assert_allclose(samples[0], start)
    np.testing.assert_allclose(samples[-1], goal)
    velocity = np.diff(samples, axis=0) / dt
    acceleration = np.diff(velocity, axis=0) / dt
    jerk = np.diff(acceleration, axis=0) / dt
    assert np.max(np.abs(velocity)) <= 0.5 + 1e-6
    assert np.max(np.abs(velocity)) > 0.49
    assert np.max(np.abs(acceleration)) <= 0.8 + 1e-6
    assert np.max(np.abs(jerk)) <= 3.0 + 1e-5
    assert np.max(np.abs(velocity[[0, -1]])) < 1e-6


@pytest.mark.parametrize("value", [[0] * 7, [0] * 6, [float("nan")] * 7])
def test_invalid_home_is_rejected_without_clipping(value):
    with pytest.raises(ValueError):
        home_joints(value)
