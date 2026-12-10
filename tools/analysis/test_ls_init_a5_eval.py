"""Regression tests for VSLAM-LS-INIT-A5 offline evaluator."""
from __future__ import annotations

import importlib.util
import math
import sys
from pathlib import Path

import numpy as np
import pytest

_ROOT = Path(__file__).resolve().parent
_SPEC = importlib.util.spec_from_file_location("ls_init_a5_eval", _ROOT / "ls_init_a5_eval.py")
assert _SPEC and _SPEC.loader
ev = importlib.util.module_from_spec(_SPEC)
sys.modules["ls_init_a5_eval"] = ev
_SPEC.loader.exec_module(ev)


def test_path_len_uses_xy_not_time_column():
    t = np.linspace(0.0, 100.0, 50)
    x = np.sin(t)
    y = np.cos(t)
    rows = np.column_stack([t, x, y, np.zeros_like(t)])
    correct = float(np.linalg.norm(np.diff(np.column_stack([x, y]), axis=0), axis=1).sum())
    assert ev.path_len_xy(rows) == pytest.approx(correct, rel=1e-9)


def test_rotation_preserves_path_length():
    t = np.linspace(0.0, 10.0, 200)
    xy = np.column_stack([2.5 * t, np.zeros_like(t)])
    gt = np.column_stack([t, xy[:, 0], xy[:, 1], np.zeros_like(t)])
    yaw = math.radians(64.0)
    bf = ev.body_frame_xy(xy, yaw)
    assert ev.path_len_xy(gt) == pytest.approx(
        float(np.linalg.norm(np.diff(bf, axis=0), axis=1).sum()),
        rel=1e-9,
    )


def test_select_primary_segment_after_clock_reset():
    seg1_t = np.linspace(47.0, 120.0, 400)
    seg1 = np.column_stack(
        [seg1_t, np.zeros_like(seg1_t), np.zeros_like(seg1_t), np.zeros_like(seg1_t)]
    )
    seg2_t = np.linspace(47.0, 580.0, 800)
    seg2_xy = np.column_stack([np.linspace(0, 380, 800), np.zeros(800)])
    seg2 = np.column_stack(
        [seg2_t, seg2_xy[:, 0], seg2_xy[:, 1], np.zeros(800)]
    )
    merged = np.vstack([seg1, seg2])
    picked, info = ev.select_primary_segment(merged)
    assert info["n_segments"] == 2
    assert info["dropped_samples"] == len(seg1)
    assert len(picked) == len(seg2)
    assert picked[-1, 0] == pytest.approx(580.0)


def test_recorder_clock_reset_splits_segments():
    seg1 = np.column_stack([np.linspace(10, 100, 50), np.zeros(50), np.zeros(50)])
    seg2 = np.column_stack([np.linspace(10, 200, 60), np.ones(60), np.zeros(60)])
    merged = np.column_stack(
        [
            np.concatenate([seg1[:, 0], seg2[:, 0]]),
            np.concatenate([seg1[:, 1], seg2[:, 1]]),
            np.concatenate([seg1[:, 2], seg2[:, 2]]),
            np.zeros(110),
        ]
    )
    assert len(ev.monotonic_segments(merged)) == 2
    picked, meta = ev.select_primary_segment(merged)
    assert meta["n_segments"] == 2
    assert len(picked) == 60


def test_interpolation_across_different_gt_rates():
    gt_slow = np.column_stack(
        [np.linspace(0, 4, 5), np.linspace(0, 4, 5), np.zeros(5), np.zeros(5)]
    )
    odom = np.column_stack(
        [[1.0, 2.0, 3.0], [9.0, 9.0, 9.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]
    )
    _, g_hi, _ = ev.associate_with_gt_interpolation(odom, gt_slow, max_interp_gap_s=2.0)
    assert len(g_hi) == 3
    assert g_hi[1, 1] == pytest.approx(2.0, abs=0.01)


def test_post_distance_lte_full_on_monotonic_gt():
    t = np.linspace(50.0, 200.0, 500)
    xy = np.column_stack([np.linspace(0, 400, 500), np.linspace(0, 400, 500)])
    gt = np.column_stack([t, xy[:, 0], xy[:, 1], np.zeros_like(t)])
    full = ev.gt_traveled_distance(gt)
    post = ev.gt_traveled_distance(gt, t_start=60.0)
    assert post <= full + 1e-6
    assert full > 0.0