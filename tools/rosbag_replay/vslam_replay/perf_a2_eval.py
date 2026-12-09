"""Extended PERF-A2 metrics on one replay output directory."""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import numpy as np

from vslam_replay.gt_reference_transform import (
    load_estimator_reference_messages,
    load_odom_csv_extended,
    resolve_reference_for_session,
    transform_gt_trajectory,
)
from vslam_replay.post_run_analysis import analyze, associate_timed, ate_metrics
from vslam_replay.estimator_params import load_localslam_params, unwrap_estimator_parameters


def _path_len(rows: np.ndarray) -> float:
    if len(rows) < 2:
        return 0.0
    return float(np.linalg.norm(np.diff(rows[:, 1:4], axis=0), axis=1).sum())


def _resample_hz(rows: np.ndarray, hz: float) -> np.ndarray:
    if len(rows) < 2:
        return rows
    t0, t1 = float(rows[0, 0]), float(rows[-1, 0])
    ts = np.arange(t0, t1, 1.0 / hz)
    out = []
    for t in ts:
        j = int(np.searchsorted(rows[:, 0], t))
        if j == 0:
            out.append(rows[0])
        elif j >= len(rows):
            out.append(rows[-1])
        else:
            a, b = rows[j - 1], rows[j]
            u = (t - a[0]) / (b[0] - a[0]) if b[0] > a[0] else 0.0
            row = a + u * (b - a)
            row[0] = t
            out.append(row)
    return np.asarray(out)


def _read_runtime_sigmas(out_dir: Path) -> dict[str, float]:
    p = out_dir / "effective_localslam_params.yaml"
    if not p.exists():
        return {}
    u = unwrap_estimator_parameters(load_localslam_params(p))
    keys = ("Sigma_cam_uv", "Sigma_a", "Sigma_att_update", "Sigma_cam_uv_anchors")
    return {k: float(u[k]) for k in keys if k in u}


def _corner_metrics(
    pe: np.ndarray,
    pg: np.ndarray,
    corner_t: float,
    delay_s: float = 0.125,
) -> dict[str, Any]:
    if len(pe) == 0:
        return {}
    t = pe[:, 0]
    pre = (t >= corner_t - 25.0) & (t <= corner_t - 3.0)
    post = (t >= corner_t + delay_s) & (t <= corner_t + 8.0)
    out: dict[str, Any] = {}
    if pre.sum() > 10:
        g = pg[pre, 1:3]
        e = pe[pre, 1:3]
        mu = g.mean(axis=0)
        v = g[-1] - g[0]
        v = v / (np.linalg.norm(v) + 1e-9)
        n = np.array([-v[1], v[0]])
        ct = np.abs((e - mu) @ n)
        out["straight_cross_track_mean_m"] = float(ct.mean())
        out["straight_cross_track_p95_m"] = float(np.percentile(ct, 95))
    if post.sum() > 5:
        err = np.linalg.norm(pe[post, 1:3] - pg[post, 1:3], axis=1)
        out["post_corner_mean_xy_m"] = float(err.mean())
        out["post_corner_max_xy_m"] = float(err.max())
        j = int(np.argmin(np.abs(t - (corner_t + 3.0))))
        if 0 <= j < len(pe):
            out["corner_overshoot_xy_m"] = float(
                np.linalg.norm(pe[j, 1:3] - pg[j, 1:3])
            )
    return out


def evaluate_run(
    output_dir: Path,
    *,
    corner_t: float,
    estimation_delay_s: float = 0.125,
) -> dict[str, Any]:
    base = analyze(output_dir)
    traj = output_dir / "trajectories"
    est = load_odom_csv_extended(traj / "localslam_odom.csv")
    gt = load_odom_csv_extended(traj / "ground_truth_odom.csv")
    refs = load_estimator_reference_messages(traj / "estimator_reference_messages.json")
    ref = resolve_reference_for_session(gt, est, refs)
    aligned = transform_gt_trajectory(gt, ref)
    win = json.loads((traj / "evaluation_window.json").read_text())
    t0, t1 = float(win["start_acq_s"]), float(win["stop_acq_s"])
    est_w = est[(est[:, 0] >= t0) & (est[:, 0] <= t1)]
    al_w = aligned[(aligned[:, 0] >= t0) & (aligned[:, 0] <= t1)]
    pe, pg, dts = associate_timed(est_w, al_w)
    phy = ate_metrics(pe[:, 1:4], pg[:, 1:4])
    dxy = np.linalg.norm(np.diff(pe[:, 1:3], axis=0), axis=1) if len(pe) > 1 else np.array([])
    dt = np.diff(pe[:, 0]) if len(pe) > 1 else np.array([])
    vel = dxy / np.maximum(dt, 1e-9) if len(dt) else np.array([])

    mr = {"paired_full_rate": {"est_m": _path_len(pe), "gt_m": _path_len(pg)}}
    for hz in (10, 5, 2, 1):
        pe_h = _resample_hz(pe, hz)
        pg_h = _resample_hz(pg, hz)
        e_l, g_l = _path_len(pe_h), _path_len(pg_h)
        mr[f"hz_{hz}"] = {
            "est_m": e_l,
            "gt_m": g_l,
            "ratio": e_l / max(g_l, 1e-9),
        }
    hf_excess = (
        mr["paired_full_rate"]["est_m"] - mr["hz_1"]["est_m"]
    ) / max(mr["hz_1"]["est_m"], 1e-9)

    diag_path = output_dir / "lslam_time_diag_summary.json"
    health: dict[str, Any] = {}
    if diag_path.exists():
        d = json.loads(diag_path.read_text())
        health = {
            "visual_compute_n": (d.get("compute_ms", {}).get("visual") or {}).get("n"),
            "frames_consumed": (d.get("temporal_b3") or {}).get("frames_consumed"),
            "meas_late": (d.get("temporal_b2") or {}).get("meas_late"),
            "prop_failure": (d.get("temporal_b2") or {}).get("prop_failure"),
            "overflow_reject": (d.get("temporal_b3") or {}).get("overflow_reject"),
            "state_lag_horizon_ns_max": (d.get("temporal_e2") or {}).get(
                "state_lag_horizon_ns_max"
            ),
        }
    rep = {
        "output_dir": str(output_dir),
        "runtime_sigmas": _read_runtime_sigmas(output_dir),
        "reference_method": base.get("gt_reference", {}).get("method"),
        "accuracy": {
            "physical_xy_rmse_m": phy.get("ate_rmse_xy"),
            "physical_z_rmse_m": phy.get("ate_rmse_z"),
            "physical_xyz_rmse_m": phy.get("ate_rmse_xyz"),
            "final_xy_m": phy.get("final_err_xy"),
            "max_xy_m": float(
                np.linalg.norm(pe[:, 1:3] - pg[:, 1:3], axis=1).max()
            )
            if len(pe)
            else None,
            "diagnostic_se2_xy_rmse_m": (base.get("ate_diagnostic_se2") or {}).get(
                "ate_rmse_xy"
            ),
            "n_pairs": len(pe),
            "assoc_dt_mean_s": float(dts.mean()) if len(dts) else None,
            "assoc_dt_p95_s": float(np.percentile(dts, 95)) if len(dts) else None,
        },
        "smoothness": {
            "path_multirate": mr,
            "hf_excess_path_fraction": float(hf_excess),
            "step_xy_median_m": float(np.median(dxy)) if len(dxy) else None,
            "step_xy_p95_m": float(np.percentile(dxy, 95)) if len(dxy) else None,
            "horiz_vel_std_m_s": float(vel.std()) if len(vel) else None,
        },
        "geometry": _corner_metrics(pe, pg, corner_t, estimation_delay_s),
        "health": health,
        "init_ok": bool(len(pe) > 50 and ref.valid),
    }
    (output_dir / "perf_a2_metrics.json").write_text(
        json.dumps(rep, indent=2), encoding="utf-8"
    )
    return rep