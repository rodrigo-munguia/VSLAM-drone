"""Monotonic acquisition-time series utilities (A5d recorder + eval)."""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import numpy as np

# Backward step larger than minor out-of-order jitter ⇒ clock reset / new segment.
CLOCK_RESET_BACKWARD_S = 0.5
# Max GT sample spacing allowed for linear interpolation at odom time.
DEFAULT_MAX_INTERP_GAP_S = 0.15


def monotonic_segments(tr: np.ndarray, time_col: int = 0) -> list[tuple[int, int]]:
    if len(tr) == 0:
        return []
    idx = [0]
    for i in range(1, len(tr)):
        if tr[i, time_col] < tr[i - 1, time_col] - CLOCK_RESET_BACKWARD_S:
            idx.append(i)
    idx.append(len(tr))
    return list(zip(idx[:-1], idx[1:], strict=False))


def dedupe_within_segment(tr: np.ndarray, time_col: int = 0) -> np.ndarray:
    if len(tr) == 0:
        return tr
    keys = np.round(tr[:, time_col] * 1000.0).astype(np.int64)
    _, idx = np.unique(keys, return_index=True)
    return tr[np.sort(idx)]


def select_primary_segment(
    tr: np.ndarray,
) -> tuple[np.ndarray, dict[str, Any], list[dict[str, Any]]]:
    segs = monotonic_segments(tr)
    summaries = []
    for a, b in segs:
        s = dedupe_within_segment(tr[a:b])
        if len(s) == 0:
            continue
        summaries.append(
            {
                "start_index": a,
                "end_index": b,
                "n_samples": len(s),
                "t_start_s": float(s[0, 0]),
                "t_end_s": float(s[-1, 0]),
            }
        )
    if not summaries:
        return tr, {"n_segments": 0}, []
    # Prefer latest t_end, then longest span.
    best_i = max(
        range(len(summaries)),
        key=lambda i: (summaries[i]["t_end_s"], summaries[i]["n_samples"]),
    )
    a, b = segs[best_i]
    primary = dedupe_within_segment(tr[a:b])
    meta = {
        "n_segments": len(summaries),
        "primary_segment_index": best_i,
        "dropped_samples": int(len(tr) - len(primary)),
        "segments": summaries,
    }
    return primary, meta, summaries


def prepare_export_series(tr: np.ndarray) -> tuple[np.ndarray, dict[str, Any]]:
    primary, meta, _ = select_primary_segment(tr)
    return primary, meta


def write_segments_sidecar(out_dir: Path, name: str, meta: dict[str, Any]) -> None:
    path = out_dir / f"{name}_segments.json"
    path.write_text(json.dumps(meta, indent=2))


def interpolate_gt_positions(
    odom_t: np.ndarray,
    gt: np.ndarray,
    max_interp_gap_s: float = DEFAULT_MAX_INTERP_GAP_S,
) -> tuple[np.ndarray, np.ndarray, dict[str, Any]]:
    """Linear GT XYZ at each odom timestamp; NaN rows rejected."""
    if len(odom_t) == 0 or len(gt) < 2:
        return (
            np.zeros((0, 4)),
            np.zeros((0, 3)),
            {"n_in": 0, "n_ok": 0, "n_reject": 0},
        )
    gt_t = gt[:, 0]
    t_min, t_max = float(gt_t[0]), float(gt_t[-1])
    seg_bounds = monotonic_segments(gt)
    seg_of = np.full(len(gt), -1, dtype=np.int32)
    for si, (a, b) in enumerate(seg_bounds):
        seg_of[a:b] = si

    est_rows = []
    gt_xyz = []
    n_reject = 0
    reasons: dict[str, int] = {}

    def rej(reason: str) -> None:
        nonlocal n_reject
        n_reject += 1
        reasons[reason] = reasons.get(reason, 0) + 1

    for t in odom_t:
        if t < t_min or t > t_max:
            rej("outside_gt_coverage")
            continue
        j = int(np.searchsorted(gt_t, t))
        if j <= 0 or j >= len(gt):
            rej("no_bracket")
            continue
        t0, t1 = gt_t[j - 1], gt_t[j]
        if t1 - t0 > max_interp_gap_s + 1e-9:
            rej("gap_too_large")
            continue
        if seg_of[j - 1] != seg_of[j] or seg_of[j - 1] < 0:
            rej("segment_boundary")
            continue
        if t < t0 - 1e-9 or t > t1 + 1e-9:
            rej("no_bracket")
            continue
        alpha = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        p0 = gt[j - 1, 1:4]
        p1 = gt[j, 1:4]
        p = (1.0 - alpha) * p0 + alpha * p1
        est_rows.append([t, np.nan, np.nan, np.nan])  # placeholder for est from caller
        gt_xyz.append(p)

    audit = {
        "n_in": int(len(odom_t)),
        "n_ok": int(len(gt_xyz)),
        "n_reject": int(n_reject),
        "reject_reasons": reasons,
        "max_interp_gap_s": max_interp_gap_s,
        "gt_t_min_s": t_min,
        "gt_t_max_s": t_max,
    }
    if not gt_xyz:
        return np.zeros((0, 4)), np.zeros((0, 3)), audit
    return np.asarray(est_rows), np.asarray(gt_xyz), audit