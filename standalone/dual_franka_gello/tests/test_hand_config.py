# Copyright 2026 The RPent Authors.
# SPDX-License-Identifier: Apache-2.0
"""Regression checks for unknown-width Hand grasp configuration."""

import json
from pathlib import Path

import pytest

CONFIG = Path(__file__).resolve().parents[1] / "config"


@pytest.mark.parametrize("side", ["left", "right", "example"])
def test_closed_grasp_accepts_recorded_object_width(side):
    hand = json.loads((CONFIG / f"arm.{side}.json").read_text())["hand"]
    assert hand["close_mode"] == "grasp"
    # The recorded grasp returned false at 24.316 mm with a zero target and
    # only 5 mm outer tolerance. Apply libfranka's documented width criterion.
    for actual_width in (0.024316, 0.001, hand["max_width"] - 0.001):
        assert (
            hand["close_width"] - hand["epsilon_inner"]
            < actual_width
            < hand["close_width"] + hand["epsilon_outer"]
        )
