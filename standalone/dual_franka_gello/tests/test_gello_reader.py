# Copyright 2026 The RPent Authors.

from __future__ import annotations

import sys
import threading
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))

from dual_franka_gello.gello import GelloReader  # noqa: E402


def test_cached_reader_rejects_stale_sample_before_mapping(monkeypatch) -> None:
    reader = GelloReader.__new__(GelloReader)
    reader._condition = threading.Condition()
    reader._reader_failure = None
    reader._latest_raw = np.zeros(8)
    reader._last_successful_read_s = 1.0
    reader._last_comm_error = -3001
    reader.config = type("Config", (), {"max_sample_age_s": 0.05})()
    reader._mapper = type(
        "Mapper",
        (),
        {"map": lambda self, value: pytest.fail("stale samples must not be mapped")},
    )()
    monkeypatch.setattr("dual_franka_gello.gello.time.monotonic", lambda: 2.0)

    with pytest.raises(RuntimeError, match="stale GELLO sample.*-3001"):
        reader.read()
