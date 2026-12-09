"""LSLAM-PERF-A3 full-rectangle metrics (extends PERF-A2 eval)."""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import numpy as np

from vslam_replay.estimator_params import load_localslam_params, unwrap_estimator_parameters
from vslam_replay.gt_reference_transform import (
    load_estimator_reference_messages,
    load_odom_csv_extended,
    resolve_reference_for_session,
    transform_gt_trajectory,
)
from vslam_replay.perf_a2_eval import _corner_metrics, _path_len, _resample_hz
from vslam_replay.post_run_analysis import analyze, associate_timed, ate_metrics


def _read_runtime_params(out_dir: Path) -> dict[str, Any]:
    p = out_dir / "effective_localslam_params.yaml"
    if not p.exists():
        return {}
    u = unwrap_estimator_parameters(load_localslam_params(p))
    keys = (
        "Sigma_cam_uv",
        "Sigma_cam_uv_anchors",
        "Sigma_a",
        "Sigma_w",
        "Sigma_att_update",
        "Visual_update_attitude_update",
    )
    return {k: u.get(k) for k in keys if k in u}


def _rel_pos_error_horizons(pe: np.ndarray, pg: np.ndarray, horizons: tuple[float, ...]) -> dict[str, float]:
    out: dict[str, float] = {}
    if len(pe) < 10:
        return out
    for h in horizons:
        errs = []
        for row in pe:
            t = row[0]
            j = int(np.argmin(np.abs(pg[:, 0] - (t + h))))
            if j >= len(pg):
                continue
            k = int(np.argmin(np.abs(pe[:, 0] - (t + h))))
            if k >= len(pe):
                continue
            errs.append(float(np.linalg.norm(pe[k, 1:3] - pg[j, 1:3])))
        if errs:
            out[f"rel_xy_rmse_{int(h)}s_m"] = float(np.sqrt(np.mean(np.square(errs))))
            out[f"rel_xy_mean_{int(h)}s_m"] = float(np.mean(errs))
    return out


def _velocity_metrics(pe: np.ndarray, pg: np.ndarray) -> dict[str, float]:
    if len(pe) < 5:
        return {}
    dpe = np.linalg.norm(np.diff(pe[:, 1:4], axis=0), axis=1)
    dt = np.diff(pe[:, 0])
    ve = dpe / np.maximum(dt, 1e-9)
    dpg = np.linalg.norm(np.diff(pg[:, 1:4], axis=0), axis=1)
    vg = dpg / np.maximum(dt, 1e-9)
    n = min(len(ve), len(vg))
    dv = ve[:n] - vg[:n]
    return {
        "horiz_speed_est_std_m_s": float(ve.std()) if len(ve) else None,
        "horiz_speed_err_std_m_s": float(dv.std()) if len(dv) else None,
        "horiz_speed_err_mean_m_s": float(dv.mean()) if len(dv) else None,
    }


def _corner_list_from_gt(pg: np.ndarray, t0: float, t1: float) -> list[float]:
    w = pg[(pg[:, 0] >= t0) & (pg[:, 0] <= t1)]
    if len(w) < 50:
        return []
    xy = w[:, 1:3]
    t = w[:, 0]
    headings = np.arctan2(np.diff(xy[:, 1]), np.diff(xy[:, 0]))
    dh = np.abs(np.arctan2(np.sin(np.diff(headings)), np.cos(np.diff(headings))))
    peaks = []
    for i in np.argsort(dh)[-8:][::-1]:
        if dh[i] > 0.25:
            peaks.append(float(t[i + 1]))
    return sorted(set(peaks))[:4]


def evaluate_run_a3(output_dir: Path, *, corner_times: list[float] | None = None) -> dict[str, Any]:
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
    xy_err = np.linalg.norm(pe[:, 1:3] - pg[:, 1:3], axis=1) if len(pe) else np.array([])
    dxy = np.linalg.norm(np.diff(pe[:, 1:3], axis=0), axis=1) if len(pe) > 1 else np.array([])
    dt = np.diff(pe[:, 0]) if len(pe) > 1 else np.array([])
    vel = dxy / np.maximum(dt, 1e-9) if len(dt) else np.array([])

    mr = {"paired_full_rate": {"est_m": _path_len(pe), "gt_m": _path_len(pg)}}
    for hz in (10, 5, 2, 1):
        pe_h = _resample_hz(pe, hz)
        pg_h = _resample_hz(pg, hz)
        e_l, g_l = _path_len(pe_h), _path_len(pg_h)
        mr[f"hz_{hz}"] = {"est_m": e_l, "gt_m": g_l, "ratio": e_l / max(g_l, 1e-9)}
    hf_excess = (mr["paired_full_rate"]["est_m"] - mr["hz_1"]["est_m"]) / max(
        mr["hz_1"]["est_m"], 1e-9
    )

    corners = corner_times or _corner_list_from_gt(al_w, t0, t1)
    corner_block: dict[str, Any] = {"corner_acq_s": corners}
    for i, ct in enumerate(corners):
        corner_block[f"corner_{i}"] = _corner_metrics(pe, pg, ct)

    diag_path = output_dir / "lslam_time_diag_summary.json"
    health: dict[str, Any] = {}
    if diag_path.exists():
        d = json.loads(diag_path.read_text())
        b2 = d.get("temporal_b2") or {}
        b3 = d.get("temporal_b3") or {}
        health = {
            "visual_compute_n": (d.get("compute_ms", {}).get("visual") or {}).get("n"),
            "frames_consumed": b3.get("frames_consumed"),
            "meas_late": b2.get("meas_late"),
            "prop_failure": b2.get("prop_failure"),
            "overflow_reject": b3.get("overflow_reject"),
            "state_lag_horizon_ns_max": (d.get("temporal_e2") or {}).get(
                "state_lag_horizon_ns_max"
            ),
        }

    rep = {
        "output_dir": str(output_dir),
        "runtime_params": _read_runtime_params(output_dir),
        "reference_method": base.get("gt_reference", {}).get("method"),
        "accuracy": {
            "physical_xy_rmse_m": phy.get("ate_rmse_xy"),
            "physical_z_rmse_m": phy.get("ate_rmse_z"),
            "physical_xyz_rmse_m": phy.get("ate_rmse_xyz"),
            "final_xy_m": phy.get("final_err_xy"),
            "max_xy_m": float(xy_err.max()) if len(xy_err) else None,
            "p95_xy_m": float(np.percentile(xy_err, 95)) if len(xy_err) else None,
            "diagnostic_se2_xy_rmse_m": (base.get("ate_diagnostic_se2") or {}).get(
                "ate_rmse_xy"
            ),
            "n_pairs": len(pe),
            **_rel_pos_error_horizons(pe, pg, (1.0, 5.0, 10.0)),
        },
        "smoothness": {
            "path_multirate": mr,
            "hf_excess_path_fraction": float(hf_excess),
            "step_xy_median_m": float(np.median(dxy)) if len(dxy) else None,
            "step_xy_p95_m": float(np.percentile(dxy, 95)) if len(dxy) else None,
            "horiz_vel_std_m_s": float(vel.std()) if len(vel) else None,
            **_velocity_metrics(pe, pg),
        },
        "geometry": corner_block,
        "health": health,
        "init_ok": bool(len(pe) > 100 and ref.valid),
    }
    (output_dir / "perf_a3_metrics.json").write_text(
        json.dumps(rep, indent=2), encoding="utf-8"
    )
    return rep


def aggregate_objective(metrics: dict[str, Any], norm: dict[str, float], weights: dict[str, float]) -> float:
    acc = metrics.get("accuracy") or {}
    sm = metrics.get("smoothness") or {}
    geom = metrics.get("geometry") or {}
    c1 = geom.get("corner_0") or {}
    vals = {
        "physical_xy_rmse_m": acc.get("physical_xy_rmse_m"),
        "hf_excess_path_fraction": sm.get("hf_excess_path_fraction"),
        "rel_xy_rmse_5s_m": acc.get("rel_xy_rmse_5s_m"),
        "post_corner_mean_xy_m": c1.get("post_corner_mean_xy_m"),
        "final_xy_m": acc.get("final_xy_m"),
    }
    score = 0.0
    wsum = 0.0
    for k, w in weights.items():
        v = vals.get(k)
        if v is None or norm.get(k, 0) <= 0:
            continue
        score += w * float(v) / norm[k]
        wsum += w
    return score / wsum if wsum else 1e9