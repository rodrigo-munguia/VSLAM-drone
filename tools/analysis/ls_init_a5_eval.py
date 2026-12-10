#!/usr/bin/env python3
"""VSLAM-LS-INIT-A5/A5b offline metrics (post-preparation, public GT frame, no Umeyama).

GT_topic (recorder gt.csv) is already webotbridge public GT (webots_gps_to_public_gt).
Do not apply EstimatorReference rotation again.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import re
from pathlib import Path

import numpy as np

try:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except ImportError:
    plt = None


def load_xyz(csv_path: Path) -> np.ndarray:
    if not csv_path.exists():
        return np.zeros((0, 4))
    rows = []
    with csv_path.open() as f:
        r = csv.DictReader(f)
        for row in r:
            rows.append(
                [float(row["t"]), float(row["x"]), float(row["y"]), float(row["z"])]
            )
    return np.array(rows, dtype=np.float64) if rows else np.zeros((0, 4))


def load_ahrs_yaw(csv_path: Path) -> np.ndarray:
    if not csv_path.exists():
        return np.zeros((0, 2))
    rows = []
    with csv_path.open() as f:
        r = csv.DictReader(f)
        for row in r:
            if "yaw" not in row:
                continue
            rows.append([float(row["t"]), float(row["yaw"])])
    return np.array(rows, dtype=np.float64) if rows else np.zeros((0, 2))


DEFAULT_MAX_INTERP_GAP_S = 0.15


def associate_with_gt_interpolation(
    odom: np.ndarray,
    gt: np.ndarray,
    max_interp_gap_s: float = DEFAULT_MAX_INTERP_GAP_S,
) -> tuple[np.ndarray, np.ndarray, dict]:
    if len(odom) == 0 or len(gt) < 2:
        return (
            np.zeros((0, 4)),
            np.zeros((0, 4)),
            {"n_in": len(odom), "n_ok": 0, "n_reject": len(odom)},
        )
    gt_t = gt[:, 0]
    t_min, t_max = float(gt_t[0]), float(gt_t[-1])
    seg_bounds = monotonic_segments(gt)
    seg_of = np.full(len(gt), -1, dtype=np.int32)
    for si, (a, b) in enumerate(seg_bounds):
        seg_of[a:b] = si

    out_e, out_g = [], []
    reasons: dict[str, int] = {}
    bracket_dts: list[float] = []

    def rej(reason: str) -> None:
        reasons[reason] = reasons.get(reason, 0) + 1

    for row in odom:
        t = float(row[0])
        if t < t_min or t > t_max:
            rej("outside_gt_coverage")
            continue
        j = int(np.searchsorted(gt_t, t))
        if j <= 0 or j >= len(gt):
            rej("no_bracket")
            continue
        t0, t1 = float(gt_t[j - 1]), float(gt_t[j])
        gap = t1 - t0
        if gap > max_interp_gap_s + 1e-9:
            rej("gap_too_large")
            continue
        if seg_of[j - 1] != seg_of[j] or seg_of[j - 1] < 0:
            rej("segment_boundary")
            continue
        alpha = (t - t0) / gap if gap > 0.0 else 0.0
        p = (1.0 - alpha) * gt[j - 1, 1:4] + alpha * gt[j, 1:4]
        out_e.append(row)
        out_g.append([t, float(p[0]), float(p[1]), float(p[2])])
        bracket_dts.append(min(t - t0, t1 - t))

    audit = {
        "n_in": int(len(odom)),
        "n_ok": int(len(out_e)),
        "n_reject": int(len(odom) - len(out_e)),
        "reject_reasons": reasons,
        "max_interp_gap_s": max_interp_gap_s,
        "max_bracket_offset_s": float(max(bracket_dts)) if bracket_dts else 0.0,
        "mean_bracket_offset_s": float(np.mean(bracket_dts)) if bracket_dts else 0.0,
        "gt_t_min_s": t_min,
        "gt_t_max_s": t_max,
    }
    if not out_e:
        return np.zeros((0, 4)), np.zeros((0, 4)), audit
    return np.asarray(out_e), np.asarray(out_g), audit


def parse_log_ref(log_text: str) -> dict:
    out = {
        "initialization_mode": None,
        "yaw_enu": 0.0,
        "origin_xy": (0.0, 0.0),
        "origin_z": 0.0,
        "robot_init": (0.0, 0.0, 0.0),
        "t0_ns": None,
        "t_cut_ns": None,
        "last_fused_ns": None,
        "fused": None,
        "rejected_post_cut": None,
        "handover_reason": "",
        "mode1_rpy": None,
        "xy_origin_detail": "",
    }
    m = re.search(r"Initialization_mode=(\S+)", log_text)
    if m:
        out["initialization_mode"] = m.group(1).rstrip(",")
    m = re.search(
        r"WEBOTb.: GT resolved epoch_id=\d+ yaw_enu=([-\d.]+) "
        r"origin_xy=\(([-\d.]+),([-\d.]+)\) origin_z=([-\d.]+) "
        r"robot_init=\(([-\d.]+),([-\d.]+),([-\d.]+)\)",
        log_text,
    )
    if m:
        out["yaw_enu"] = float(m.group(1))
        out["origin_xy"] = (float(m.group(2)), float(m.group(3)))
        out["origin_z"] = float(m.group(4))
        out["robot_init"] = (float(m.group(5)), float(m.group(6)), float(m.group(7)))
    m = re.search(
        r"Mode1 C1 init:.* rpy=\(([-\d.]+),([-\d.]+),([-\d.]+)\)",
        log_text,
    )
    if m:
        out["mode1_rpy"] = (float(m.group(1)), float(m.group(2)), float(m.group(3)))
    m = re.search(
        r"External XY origin at t0:.* detail=(\S+)",
        log_text,
    )
    if m:
        out["xy_origin_detail"] = m.group(1)
    m = re.search(
        r"event=handover_completed.*?t0_ns=(\d+) t_cut_ns=(\d+) last_fused_ns=(-?\d+).*?"
        r"fused=(\d+).*?rejected_post_cut=(\d+).*?reason=(\S+)",
        log_text,
    )
    if m:
        out["t0_ns"] = int(m.group(1))
        out["t_cut_ns"] = int(m.group(2))
        out["last_fused_ns"] = int(m.group(3))
        out["fused"] = int(m.group(4))
        out["rejected_post_cut"] = int(m.group(5))
        out["handover_reason"] = m.group(6)
    else:
        m = re.search(
            r"event=aiding_begin.*?t0_ns=(\d+) t_cut_ns=(\d+)",
            log_text,
        )
        if m:
            out["t0_ns"] = int(m.group(1))
            out["t_cut_ns"] = int(m.group(2))
    return out


def _xyz_cols(tr: np.ndarray) -> np.ndarray:
    if tr.shape[1] >= 4:
        return tr[:, 1:4]
    return tr[:, :3]


def monotonic_segments(tr: np.ndarray, time_col: int = 0) -> list[tuple[int, int]]:
    if len(tr) == 0:
        return []
    idx = [0]
    for i in range(1, len(tr)):
        if tr[i, time_col] < tr[i - 1, time_col] - 0.5:
            idx.append(i)
    idx.append(len(tr))
    return list(zip(idx[:-1], idx[1:], strict=False))


def select_primary_segment(tr: np.ndarray) -> tuple[np.ndarray, dict]:
    """Keep one contiguous acquisition-time segment (drops sim-clock resets)."""
    if len(tr) == 0:
        return tr, {"n_segments": 0, "segment_index": None, "dropped_samples": 0}
    segs = monotonic_segments(tr)
    if len(segs) == 1:
        return tr, {
            "n_segments": 1,
            "segment_index": 0,
            "dropped_samples": 0,
            "t_span_s": float(tr[-1, 0] - tr[0, 0]),
        }
    best_i, best_key = 0, None
    for i, (a, b) in enumerate(segs):
        s = tr[a:b]
        path = path_len_xy(s)
        key = (float(s[-1, 0]), path, b - a)
        if best_key is None or key > best_key:
            best_key, best_i = key, i
    a, b = segs[best_i]
    out = tr[a:b].copy()
    return out, {
        "n_segments": len(segs),
        "segment_index": best_i,
        "dropped_samples": int(len(tr) - (b - a)),
        "t_span_s": float(out[-1, 0] - out[0, 0]),
        "path_m": path_len_xy(out),
    }


def path_len_xy(tr: np.ndarray) -> float:
    xyz = _xyz_cols(tr)
    if len(xyz) < 2:
        return 0.0
    return float(np.linalg.norm(np.diff(xyz[:, :2], axis=0), axis=1).sum())


def gt_traveled_distance(
    gt: np.ndarray,
    t_start: float | None = None,
    t_end: float | None = None,
) -> float:
    if len(gt) == 0:
        return 0.0
    mask = np.ones(len(gt), dtype=bool)
    if t_start is not None:
        mask &= gt[:, 0] >= t_start
    if t_end is not None:
        mask &= gt[:, 0] <= t_end
    return path_len_xy(gt[mask])


def body_frame_xy(xy: np.ndarray, yaw_enu: float) -> np.ndarray:
    c, s = math.cos(yaw_enu), math.sin(yaw_enu)
    xb = c * xy[:, 0] + s * xy[:, 1]
    yb = -s * xy[:, 0] + c * xy[:, 1]
    return np.column_stack([xb, yb])


def association_audit(est_t: np.ndarray, gt_rows: np.ndarray) -> dict:
    if len(est_t) == 0:
        return {"n": 0, "max_dt_s": 0.0, "gt_index_repeats": 0}
    gt_t = gt_rows[:, 0]
    dts, gix = [], []
    for t in est_t:
        j = int(np.searchsorted(gt_t, t))
        cands = [k for k in (j - 1, j, j + 1) if 0 <= k < len(gt_t)]
        best, best_dt = None, 1e9
        for k in cands:
            dt = abs(gt_t[k] - t)
            if dt < best_dt:
                best_dt, best = dt, k
        if best is not None:
            dts.append(best_dt)
            gix.append(best)
    repeats = 0
    for i in range(1, len(gix)):
        if gix[i] == gix[i - 1]:
            repeats += 1
    return {
        "n": len(dts),
        "max_dt_s": float(max(dts)) if dts else 0.0,
        "mean_dt_s": float(np.mean(dts)) if dts else 0.0,
        "gt_index_repeats": int(repeats),
    }


def t0_mode1_enable(gt: np.ndarray) -> float | None:
    """Mode 1/2 EKF enable at home (recordings may start mid pre-enable leg)."""
    mask = (gt[:, 0] >= 47.5) & (gt[:, 0] <= 50.5)
    if not np.any(mask):
        return None
    idx = np.where(mask)[0]
    best = idx[int(np.argmin(np.hypot(gt[idx, 1], gt[idx, 2])))]
    return float(gt[best, 0])


def t0_legacy_home(gt: np.ndarray) -> float | None:
    """Legacy init at home after StartSLAM (recording may omit pre-enable leg)."""
    mask = (gt[:, 0] >= 47.0) & (gt[:, 0] <= 50.0)
    if not np.any(mask):
        return None
    idx = np.where(mask)[0]
    best = idx[int(np.argmin(np.hypot(gt[idx, 1], gt[idx, 2])))]
    return float(gt[best, 0])


def parse_authoritative_t0_ns(log_text: str) -> tuple[float | None, str]:
    patterns = [
        (
            r"Initialization status event=initialization_epoch.*?t0_ns=(\d+)",
            "log_initialization_epoch",
        ),
        (r"Mode1 C1 init:.*?t0_ns=(\d+)", "log_mode1_c1_t0_ns"),
        (r"event=aiding_begin.*?t0_ns=(\d+)", "log_aiding_begin_t0_ns"),
        (r"event=handover_completed.*?t0_ns=(\d+)", "log_handover_t0_ns"),
    ]
    for pat, method in patterns:
        m = re.search(pat, log_text)
        if m:
            return int(m.group(1)) * 1e-9, method
    return None, ""


def t0_acquisition_s(
    log_text: str, gt: np.ndarray, init_mode: str | None
) -> tuple[float, str, bool]:
    """EKF initialization epoch in acquisition (sim) time."""
    t0_auth, method = parse_authoritative_t0_ns(log_text)
    if t0_auth is not None:
        return t0_auth, method, False
    if init_mode == "legacy_instant":
        t0 = t0_legacy_home(gt)
        if t0 is not None:
            return t0, "legacy_home_min_radius", True
    t0 = t0_mode1_enable(gt)
    if t0 is not None:
        return t0, "mode1_home_min_radius", True
    if len(gt) >= 1:
        return float(gt[0, 0]), "gt_recording_start", True
    raise ValueError("cannot determine t0")


def path_len_xyz(xyz: np.ndarray) -> float:
    return path_len_xy(xyz)


def rmse_xy(a: np.ndarray, b: np.ndarray) -> float:
    d = a[:, :2] - b[:, :2]
    return float(np.sqrt((np.sum(d * d, axis=1)).mean()))


def endpoint_err(a: np.ndarray, b: np.ndarray) -> float:
    d = a[-1] - b[-1]
    return float(np.linalg.norm(d[:2]))


def yaw_at_t(ahrs: np.ndarray, t: float) -> float | None:
    if len(ahrs) == 0:
        return None
    j = int(np.searchsorted(ahrs[:, 0], t))
    cands = [k for k in (j - 1, j) if 0 <= k < len(ahrs)]
    if not cands:
        return None
    best = min(cands, key=lambda k: abs(ahrs[k, 0] - t))
    return float(ahrs[best, 1])


def prep_audit(gt: np.ndarray, t0: float, t_eval: float) -> dict:
    win = gt[(gt[:, 0] >= t0) & (gt[:, 0] < t_eval)]
    if len(win) < 2:
        return {
            "gt_path_m": 0.0,
            "net_disp_m": 0.0,
            "v_mean_mps": 0.0,
            "v_max_mps": 0.0,
        }
    spd = np.linalg.norm(
        np.diff(win[:, 1:3], axis=0) / (np.diff(win[:, 0])[:, None] + 1e-9), axis=1
    )
    return {
        "gt_path_m": path_len_xy(win),
        "net_disp_m": float(np.linalg.norm(win[-1, 1:3] - win[0, 1:3])),
        "v_mean_mps": float(spd.mean()),
        "v_max_mps": float(spd.max()),
    }


def rectangle_coverage(gt_xyz: np.ndarray) -> dict:
    if len(gt_xyz) == 0:
        return {
            "x_max": 0.0,
            "y_max": 0.0,
            "x_min": 0.0,
            "y_min": 0.0,
            "path_m": 0.0,
        }
    xyz = _xyz_cols(gt_xyz)
    xy = xyz[:, :2]
    return {
        "x_min": float(xy[:, 0].min()),
        "x_max": float(xy[:, 0].max()),
        "y_min": float(xy[:, 1].min()),
        "y_max": float(xy[:, 1].max()),
        "path_m": path_len_xyz(xyz),
    }


def eval_run(
    run_dir: Path,
    eval_offset_s: float,
    t_end_cap: float | None = None,
    t0_override_s: float | None = None,
) -> dict:
    log = (
        (run_dir / "launch_mission.log").read_text(errors="replace")
        if (run_dir / "launch_mission.log").exists()
        else ""
    )
    ref = parse_log_ref(log)
    odom_raw = load_xyz(run_dir / "odom.csv")
    gt_raw = load_xyz(run_dir / "gt.csv")
    gt, gt_seg_info = select_primary_segment(gt_raw)
    odom, odom_seg_info = select_primary_segment(odom_raw)
    ahrs = load_ahrs_yaw(run_dir / "ahrs.csv")
    t0, t0_method, t0_approximate = t0_acquisition_s(
        log, gt, ref.get("initialization_mode")
    )
    if t0_override_s is not None:
        t0 = float(t0_override_s)
        t0_method = f"{t0_method}_sensitivity_override"
        t0_approximate = True
    t_eval = t0 + eval_offset_s

    est_e, gt_g, interp_audit = associate_with_gt_interpolation(
        odom, gt, max_interp_gap_s=DEFAULT_MAX_INTERP_GAP_S
    )
    if len(est_e) == 0:
        raise RuntimeError(f"{run_dir}: no associated samples")

    # gt.csv is already public GT (GT_topic); odom is public LocalSLAM output.
    est_xyz = est_e[:, 1:4]
    gt_pub = gt_g[:, 1:4]

    mask_eval = est_e[:, 0] >= t_eval
    if t_end_cap is not None:
        mask_eval &= est_e[:, 0] <= t_end_cap
    if not np.any(mask_eval):
        raise RuntimeError(f"{run_dir}: empty post-eval window")

    e_eval = est_xyz[mask_eval]
    g_eval = gt_pub[mask_eval]
    t_eval_abs = est_e[mask_eval, 0]

    rel_e = e_eval - e_eval[0]
    rel_g = g_eval - g_eval[0]
    rel_d = rel_e - rel_g
    err0 = e_eval[0] - g_eval[0]

    prep = prep_audit(gt, t0, t_eval)
    coverage_full = rectangle_coverage(gt)
    post_gt_mask = gt[:, 0] >= t_eval
    if t_end_cap is not None:
        post_gt_mask &= gt[:, 0] <= t_end_cap
    coverage_post = rectangle_coverage(gt[post_gt_mask])
    gt_full_m = gt_traveled_distance(gt)
    gt_post_m = gt_traveled_distance(
        gt,
        t_start=t_eval,
        t_end=t_end_cap,
    )
    yaw_enable = yaw_at_t(ahrs, t0)

    out = {
        "run_dir": str(run_dir),
        "initialization_mode": ref.get("initialization_mode"),
        "t0_s": t0,
        "t0_method": t0_method,
        "t0_approximate": t0_approximate,
        "t0_ns": int(round(t0 * 1e9)),
        "t_eval_s": t_eval,
        "t_cut_s": (ref["t_cut_ns"] * 1e-9) if ref.get("t_cut_ns") else None,
        "t_end_cap_s": t_end_cap,
        "yaw_enu": ref["yaw_enu"],
        "yaw_ahrs_at_t0_rad": yaw_enable,
        "yaw_ahrs_at_t0_deg": (
            math.degrees(yaw_enable) if yaw_enable is not None else None
        ),
        "mode1_rpy": ref.get("mode1_rpy"),
        "prep_interval": prep,
        "coverage_full_gt": coverage_full,
        "coverage_post_eval_gt": coverage_post,
        "gt_segment": gt_seg_info,
        "odom_segment": odom_seg_info,
        "gt_distance_full_m": gt_full_m,
        "interpolation_audit": interp_audit,
        "n_eval": int(mask_eval.sum()),
        "err_at_eval_start_xy_m": float(np.linalg.norm(err0[:2])),
        "err_at_eval_start_z_m": float(abs(err0[2])),
        "ate_rmse_xy_m": rmse_xy(e_eval, g_eval),
        "rel_disp_rmse_xy_m": float(
            np.sqrt((rel_d[:, 0] ** 2 + rel_d[:, 1] ** 2).mean())
        ),
        "endpoint_xy_m": endpoint_err(e_eval, g_eval),
        "endpoint_drift_xy_m": float(np.linalg.norm(rel_d[-1, :2])),
        "drift_per_distance": float(
            np.linalg.norm(rel_d[-1, :2]) / gt_post_m
        )
        if gt_post_m > 1.0
        else None,
        "gt_distance_post_eval_m": gt_post_m,
        "gt_distance_post_eval_odom_assoc_m": path_len_xy(g_eval),
        "z_rmse_m": float(np.sqrt(((e_eval[:, 2] - g_eval[:, 2]) ** 2).mean())),
        "handover": {
            "fused": ref.get("fused"),
            "last_fused_ns": ref.get("last_fused_ns"),
            "t_cut_ns": ref.get("t_cut_ns"),
            "rejected_post_cut": ref.get("rejected_post_cut"),
            "reason": ref.get("handover_reason"),
        },
        "series": {
            "t": t_eval_abs.tolist(),
            "err_xy": np.linalg.norm(e_eval[:, :2] - g_eval[:, :2], axis=1).tolist(),
            "gt_xy": g_eval[:, :2].tolist(),
            "est_xy": e_eval[:, :2].tolist(),
        },
    }
    return out


def plot_svg_trajectories(results: list[dict], fig_dir: Path, suffix: str = "") -> None:
    """Minimal SVG when matplotlib is unavailable."""
    if plt is not None:
        return
    fig_dir.mkdir(parents=True, exist_ok=True)
    all_xy = []
    for res in results:
        all_xy.extend(res["series"]["gt_xy"])
        all_xy.extend(res["series"]["est_xy"])
    if not all_xy:
        return
    pts = np.asarray(all_xy)
    pad = 10.0
    xmin, ymin = pts.min(axis=0) - pad
    xmax, ymax = pts.max(axis=0) + pad
    w, h = 800, 800

    def mapxy(x, y):
        sx = (x - xmin) / max(xmax - xmin, 1e-6) * (w - 40) + 20
        sy = h - ((y - ymin) / max(ymax - ymin, 1e-6) * (h - 40) + 20)
        return sx, sy

    colors = ["#1f77b4", "#ff7f0e", "#2ca02c"]
    lines = [
        '<svg xmlns="http://www.w3.org/2000/svg" '
        f'width="{w}" height="{h}" viewBox="0 0 {w} {h}">',
        "<rect width='100%' height='100%' fill='white'/>",
    ]
    for res, col in zip(results, colors, strict=False):
        gx = np.asarray(res["series"]["gt_xy"])
        ex = np.asarray(res["series"]["est_xy"])
        for arr, dash in ((gx, "6,4"), (ex, "")):
            if len(arr) < 2:
                continue
            coords = " ".join(
                f"{mapxy(x,y)[0]:.1f},{mapxy(x,y)[1]:.1f}"
                for x, y in arr[:: max(1, len(arr) // 400)]
            )
            lines.append(
                f"<polyline fill='none' stroke='{col}' stroke-width='1.5' "
                f"stroke-dasharray='{dash}' points='{coords}'/>"
            )
    lines.append("</svg>")
    (fig_dir / f"trajectories_post_eval{suffix}.svg").write_text("\n".join(lines))


def plot_comparative(
    results: list[dict], fig_dir: Path, labels: list[str], suffix: str = ""
) -> None:
    if plt is None:
        return
    fig_dir.mkdir(parents=True, exist_ok=True)
    colors = ["#1f77b4", "#ff7f0e", "#2ca02c"]
    fig, ax = plt.subplots(figsize=(8, 8))
    for res, lab, col in zip(results, labels, colors, strict=False):
        s = res["series"]
        gx = np.asarray(s["gt_xy"])
        ex = np.asarray(s["est_xy"])
        ax.plot(gx[:, 0], gx[:, 1], "--", color=col, alpha=0.5, label=f"{lab} GT")
        ax.plot(ex[:, 0], ex[:, 1], "-", color=col, label=f"{lab} odom")
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("public odom x [m]")
    ax.set_ylabel("public odom y [m]")
    ax.set_title("Post-eval trajectories (GT_topic public frame)")
    ax.legend(fontsize=8, loc="best")
    fig.tight_layout()
    fig.savefig(fig_dir / f"trajectories_post_eval{suffix}.png", dpi=150)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(9, 4))
    for res, lab, col in zip(results, labels, colors, strict=False):
        err = np.asarray(res["series"]["err_xy"])
        gxy = np.asarray(res["series"]["gt_xy"])
        cum_g = np.zeros(len(err))
        if len(gxy) > 1:
            cum_g = np.cumsum(np.linalg.norm(np.diff(gxy, axis=0), axis=1))
            cum_g = np.concatenate([[0.0], cum_g])
        ax.plot(cum_g, err, color=col, label=lab)
    ax.set_xlabel("GT path length from eval start [m]")
    ax.set_ylabel("XY position error [m]")
    ax.set_title("XY error vs traveled distance (post-eval)")
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(fig_dir / f"xy_error_vs_distance{suffix}.png", dpi=150)
    plt.close(fig)


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("--evidence-dir", type=Path, required=True)
    p.add_argument("--eval-offset-s", type=float, default=10.0)
    p.add_argument(
        "--out-name",
        type=str,
        default="a5_metrics.json",
        help="metrics JSON filename under evidence-dir",
    )
    p.add_argument(
        "--bc-only",
        action="store_true",
        help="Mode 1 vs 2 only with common end-time cap",
    )
    p.add_argument(
        "--sensitivity",
        action="store_true",
        help="Emit t0±1s rel-RMSE sensitivity (approximate t0 only)",
    )
    args = p.parse_args()
    evid = args.evidence_dir
    runs = [
        ("A", evid / "raw/run_a_legacy_instant"),
        ("B", evid / "raw/run_b_historical_attitude"),
        ("C", evid / "raw/run_c_navigation_aided"),
    ]

    t_end_cap = None
    bc_results = None
    if args.bc_only:
        pre = [
            eval_run(rd, args.eval_offset_s) for _, rd in runs[1:]
        ]
        t_end_cap = min(r["series"]["t"][-1] for r in pre)
        bc_results = [
            eval_run(runs[1][1], args.eval_offset_s, t_end_cap),
            eval_run(runs[2][1], args.eval_offset_s, t_end_cap),
        ]
        summary = {
            "eval_offset_s": args.eval_offset_s,
            "gt_frame_note": (
                "gt.csv is GT_topic public frame; no EstimatorReference re-transform"
            ),
            "runs_bc_capped": bc_results,
            "t_end_cap_bc_s": t_end_cap,
        }
    else:
        raw_results = [eval_run(rd, args.eval_offset_s) for _, rd in runs]
        sensitivity = None
        if args.sensitivity:
            sensitivity = {}
            for label, rd in runs:
                base = eval_run(rd, args.eval_offset_s)
                t0 = base["t0_s"]
                row = {"t0_nominal_s": t0, "t0_approximate": base["t0_approximate"]}
                for dt in (-1.0, 0.0, 1.0):
                    r = eval_run(rd, args.eval_offset_s, t0_override_s=t0 + dt)
                    row[f"dt_{dt:+.0f}s"] = {
                        "t_eval_s": r["t_eval_s"],
                        "rel_disp_rmse_xy_m": r["rel_disp_rmse_xy_m"],
                        "gt_distance_post_eval_m": r["gt_distance_post_eval_m"],
                    }
                sensitivity[label] = row
        summary = {
            "eval_offset_s": args.eval_offset_s,
            "max_interp_gap_s": DEFAULT_MAX_INTERP_GAP_S,
            "gt_frame_note": (
                "gt.csv is GT_topic public frame; no EstimatorReference re-transform"
            ),
            "runs_all": raw_results,
            "runs_bc_capped": None,
            "t_end_cap_bc_s": None,
            "t0_sensitivity": sensitivity,
        }
    out_json = evid / args.out_name
    out_json.write_text(json.dumps(summary, indent=2))

    fig_dir = evid / "figures"
    if args.bc_only and bc_results:
        plot_comparative(bc_results, fig_dir, ["B historical", "C nav_aided"], "_bc")
        plot_svg_trajectories(bc_results, fig_dir, "_bc")
    elif not args.bc_only:
        plot_comparative(
            summary["runs_all"],
            fig_dir,
            ["A legacy", "B historical", "C nav_aided"],
            "",
        )
        plot_svg_trajectories(summary["runs_all"], fig_dir, "")

    print(json.dumps(summary, indent=2)[:4000])


if __name__ == "__main__":
    main()