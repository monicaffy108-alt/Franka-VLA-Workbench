# Copyright 2026 The RPent Authors. Apache-2.0.
"""Offline dual-camera pairing and preview preprocessing checks."""

from __future__ import annotations

import numpy as np
import pytest

from robots.franka.vr_cameras import CameraSample, DualCameraSampler, resize_with_pad


def _sample(stamp: float, frame_id: int, *, ready: float | None = None) -> CameraSample:
    return CameraSample(
        rgb=np.zeros((10, 20, 3), dtype=np.uint8),
        depth_m=np.ones((10, 20), dtype=np.float32),
        receive_monotonic_s=stamp,
        ready_monotonic_s=stamp if ready is None else ready,
        source_time_s=stamp,
        source_clock="test",
        frame_id=frame_id,
        contract={},
    )


def test_pairing_prefers_freshest_pair_without_rewriting_timestamps():
    main = [_sample(9.89, 1), _sample(9.95, 2)]
    wrist = [_sample(9.90, 3), _sample(9.99, 4)]
    first, second = DualCameraSampler._best_pair(
        main, wrist, now=10.0, max_age_s=0.2, max_skew_s=0.08
    )
    assert first.receive_monotonic_s == 9.95
    assert second.receive_monotonic_s == 9.99


def test_pairing_rejects_stale_or_high_skew_views():
    with pytest.raises(ValueError, match="No fresh"):
        DualCameraSampler._best_pair(
            [_sample(9.0, 1)],
            [_sample(9.9, 2)],
            now=10.0,
            max_age_s=0.2,
            max_skew_s=0.08,
        )


def test_pairing_uses_only_frames_ready_before_observation_time():
    first, second = DualCameraSampler._best_pair(
        [_sample(9.8, 1), _sample(9.95, 2, ready=10.01)],
        [_sample(9.81, 3), _sample(9.96, 4, ready=10.01)],
        now=10.0,
        max_age_s=0.2,
        max_skew_s=0.08,
    )
    assert first.frame_id == 1
    assert second.frame_id == 3


def test_resize_with_pad_preserves_fixed_shape_and_rgb_dtype():
    image = np.full((10, 20, 3), 127, dtype=np.uint8)
    resized = resize_with_pad(image, 224, 224)
    assert resized.shape == (224, 224, 3)
    assert resized.dtype == np.uint8
    assert np.count_nonzero(resized) > 0
