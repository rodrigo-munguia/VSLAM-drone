"""Tests for trajectory_time_series segment export helpers."""
from __future__ import annotations

import numpy as np

from trajectory_time_series import prepare_export_series


def test_prepare_export_writes_primary_only():
    seg1 = np.array([[0.0, 0.0, 0.0, 0.0], [50.0, 1.0, 0.0, 0.0]])
    seg2 = np.array([[10.0, 0.0, 0.0, 0.0], [200.0, 2.0, 0.0, 0.0]])
    merged = np.vstack([seg1, seg2])
    primary, meta = prepare_export_series(merged)
    assert meta["n_segments"] == 2
    assert len(primary) == len(seg2)
    assert primary[-1, 0] == 200.0