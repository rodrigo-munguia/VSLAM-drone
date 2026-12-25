#!/usr/bin/env python3
"""Comparative A8 metrics: accuracy, attitude, visual, latency, stability plots/tables."""
from __future__ import annotations
import argparse, csv, json, math
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[3]
ART = ROOT / "artifacts/experiments/lslam-quat-a8"
EVID = ROOT / "docs/evidence/lslam-quat-a8"
TABLES = EVID / "tables"
PLOTS = EVID / "plots"

def load_events(path: Path):
    truth, aligned, odom, vel = [], [], [], []
    meta = {"landmark_counts": [], "track_features": [], "track_anchors": []}
    with path.open() as f:
        for line in f:
            row = json.loads(line)
            kind = row.get("kind")
            if kind == "truth":
                truth.append((row["k"], row["xyz"]))
            elif kind == "aligned":
                aligned.append((row["k"], row["xyz"]))
            elif kind in ("odometry", "odom"):
                xyz = row.get("xyz") or row.get("p")
                if xyz is not None:
                    odom.append((row["k"], xyz))
                bv = row.get("body_velocity")
                if bv is not None:
                    vel.append((row["k"], bv))
            elif kind == "landmarks":
                meta["landmark_counts"].append(int(row.get("n", 0) or 0))
            elif kind == "tracks":
                meta["track_features"].append(int(row.get("features", 0) or 0))
                meta["track_anchors"].append(int(row.get("anchors", 0) or 0))
            elif kind in ("enable", "reference", "image", "ahrs", "laser"):
                meta[kind] = meta.get(kind, 0) + (1 if kind not in ("enable", "reference") else 0)
                if kind in ("enable", "reference"):
                    meta[kind] = row
    return truth, aligned, odom, vel, meta

def match_series(gt_series, series):
    if not gt_series or not series:
        return np.empty((0,)), np.empty((0, 3)), np.empty((0, 3))
    ks = np.asarray([g[0] for g in gt_series], dtype=np.float64)
    gxyz = np.asarray([g[1] for g in gt_series], dtype=np.float64)
    oks = np.asarray([o[0] for o in series], dtype=np.float64)
    oxyz = np.asarray([o[1] for o in series], dtype=np.float64)
    m = (oks >= ks[0]) & (oks <= ks[-1])
    oks, oxyz = oks[m], oxyz[m]
    idx = np.searchsorted(ks, oks, side="left")
    idx = np.clip(idx, 1, len(ks) - 1)
    t0, t1 = ks[idx - 1], ks[idx]
    w = np.where(t1 > t0, (oks - t0) / (t1 - t0), 0.0)
    gt = (1.0 - w)[:, None] * gxyz[idx - 1] + w[:, None] * gxyz[idx]
    return oks, oxyz, gt

def rpy_to_R(r, p, y):
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    # ZYX: R = Rz(y) Ry(p) Rx(r)
    return np.array([
        [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
        [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
        [-sp, cp*sr, cp*cr],
    ], dtype=np.float64)

def rot_err_deg(R_gt, R_est):
    M = R_gt.T @ R_est
    tr = float(np.trace(M))
    c = max(-1.0, min(1.0, (tr - 1.0) * 0.5))
    return math.degrees(math.acos(c))

def load_flight_attitude(run_dir: Path):
    """Return list of (t_s, rpy_xyz, pos_xyz) from flight.jsonl (MC or FW)."""
    path = run_dir / "dataset" / "flight.jsonl"
    out = []
    if not path.exists():
        return out
    with path.open() as f:
        for line in f:
            e = json.loads(line)
            if "webots_time" in e and e.get("attitude") is not None and e.get("position") is not None:
                att = e["attitude"]
                if len(att) >= 3:
                    out.append((float(e["webots_time"]), [float(att[0]), float(att[1]), float(att[2])],
                                [float(x) for x in e["position"]]))
            elif e.get("record") == "mission_tick" or "webots_time_s" in e:
                t = e.get("webots_time_s")
                model = e.get("model") or {}
                r = model.get("body_roll")
                p = model.get("body_pitch")
                y = model.get("body_heading")
                pos = e.get("webots_position") or (model.get("state") or {}).get("position")
                if t is not None and r is not None and p is not None and y is not None and pos is not None:
                    out.append((float(t), [float(r), float(p), float(y)], [float(x) for x in pos]))
    return out

def load_diag_attitude(run_dir: Path):
    """Estimator physical RPY from dynamic_diag (phi,theta,psi) after AHRS updates."""
    path = run_dir / "dynamic_diag.csv"
    rows = []
    if not path.exists():
        return rows
    with path.open() as f:
        r = csv.DictReader(f)
        for row in r:
            if row.get("phase") not in ("after", "before"):
                continue
            # Prefer post-correction snapshots when available
            try:
                t_ms = float(row["meas_time_ms"])
                rows.append((
                    t_ms * 1e-3,
                    [float(row["phi"]), float(row["theta"]), float(row["psi"])],
                    [float(row["x"]), float(row["y"]), float(row["z"])],
                    row.get("stage"),
                    row.get("phase"),
                    float(row.get("comp_ms") or 0.0),
                    float(row.get("pred_dt") or 0.0),
                ))
            except (KeyError, ValueError):
                continue
    return rows

def attitude_rmse(flight, diag):
    """Match diag AHRS-after samples to flight GT by time; return physical rot RMSE deg."""
    if not flight or not diag:
        return None, []
    # Use after-phase AHRS only
    est = [(t, rpy) for t, rpy, *_rest in diag if _rest[0] == "AHRS" and _rest[1] == "after"]
    if not est:
        est = [(t, rpy) for t, rpy, *_ in diag]
    ft = np.asarray([x[0] for x in flight])
    errs = []
    for t, rpy in est:
        if t < ft[0] - 0.5 or t > ft[-1] + 0.5:
            continue
        i = int(np.clip(np.searchsorted(ft, t), 1, len(ft) - 1))
        if abs(ft[i] - t) > abs(ft[i - 1] - t):
            i = i - 1
        if abs(ft[i] - t) > 0.25:
            continue
        R_gt = rpy_to_R(*flight[i][1])
        R_est = rpy_to_R(*rpy)
        errs.append(rot_err_deg(R_gt, R_est))
    if not errs:
        return None, []
    arr = np.asarray(errs, dtype=np.float64)
    return float(np.sqrt(np.mean(arr ** 2))), arr

def visual_stats(run_dir: Path):
    path = run_dir / "visual.csv"
    out = {"rows": 0}
    if not path.exists():
        return out
    totals = []
    corrects = []
    accepted = []
    matches = []
    feats = []
    with path.open() as f:
        r = csv.DictReader(f)
        for row in r:
            out["rows"] += 1
            try:
                totals.append(float(row["total_ms"]))
                corrects.append(float(row["correct_ms"]))
                accepted.append(float(row["accepted"]))
                matches.append(float(row["n_matches"]))
                feats.append(float(row["n_feats"]))
            except (KeyError, ValueError):
                pass
    if totals:
        a = np.asarray(totals)
        out["total_ms_median"] = float(np.median(a))
        out["total_ms_p95"] = float(np.percentile(a, 95))
        out["correct_ms_median"] = float(np.median(corrects))
        out["mean_accepted"] = float(np.mean(accepted))
        out["mean_matches"] = float(np.mean(matches))
        out["mean_feats"] = float(np.mean(feats))
        out["sum_accepted"] = float(np.sum(accepted))
    return out

def diag_latency(diag):
    if not diag:
        return {}
    # comp_ms on AHRS after + any stage
    comps = [d[5] for d in diag if d[5] > 0]
    preds = [d[6] for d in diag if d[6] > 0]
    out = {}
    if comps:
        a = np.asarray(comps)
        out["comp_ms_median"] = float(np.median(a))
        out["comp_ms_p95"] = float(np.percentile(a, 95))
    if preds:
        out["pred_dt_median_s"] = float(np.median(preds))
    return out

def numerical_checks(run_dir: Path, att: str):
    """Lightweight finite/PSD-ish checks from dynamic_diag."""
    path = run_dir / "dynamic_diag.csv"
    verdict = {"finite": True, "cov_nonneg_diag": True, "rows": 0}
    if not path.exists():
        verdict["available"] = False
        return verdict
    verdict["available"] = True
    with path.open() as f:
        r = csv.DictReader(f)
        for row in r:
            verdict["rows"] += 1
            vals = []
            for k in ("x", "y", "z", "phi", "theta", "psi", "Pxx", "Pyy", "Pzz", "Ppp", "Ptt", "Pss"):
                try:
                    v = float(row[k])
                except (KeyError, ValueError):
                    continue
                vals.append(v)
                if not math.isfinite(v):
                    verdict["finite"] = False
                if k.startswith("P") and v < -1e-9:
                    verdict["cov_nonneg_diag"] = False
    verdict["ok"] = bool(verdict["finite"] and verdict["cov_nonneg_diag"])
    return verdict

def assess_run(exp_id: str):
    run_dir = ART / exp_id
    truth, aligned, odom, vel, meta = load_events(run_dir / "events.jsonl")
    gt = aligned if len(aligned) > 10 else truth
    ks, oxyz, gxyz = match_series(gt, odom)
    err = oxyz - gxyz if len(oxyz) else np.empty((0, 3))
    summary = {
        "exp_id": exp_id,
        "n_truth": len(truth),
        "n_aligned": len(aligned),
        "gt_series": "aligned" if gt is aligned else "truth",
        "n_odom": len(odom),
        "n_matched": int(err.shape[0]),
    }
    if err.size:
        e_xy = np.linalg.norm(err[:, :2], axis=1)
        e_3d = np.linalg.norm(err, axis=1)
        summary.update({
            "rmse_xy_m": float(np.sqrt(np.mean(e_xy ** 2))),
            "rmse_z_m": float(np.sqrt(np.mean(err[:, 2] ** 2))),
            "rmse_3d_m": float(np.sqrt(np.mean(e_3d ** 2))),
            "endpoint_3d_m": float(e_3d[-1]),
            "endpoint_xy_m": float(e_xy[-1]),
            "mean_abs_xy_m": float(np.mean(e_xy)),
        })
        # relative trajectory error: successive delta mismatch
        if len(oxyz) > 10:
            d_o = np.diff(oxyz, axis=0)
            d_g = np.diff(gxyz, axis=0)
            rte = np.linalg.norm(d_o - d_g, axis=1)
            summary["rte_rmse_m"] = float(np.sqrt(np.mean(rte ** 2)))
    if meta.get("landmark_counts"):
        summary["peak_landmarks"] = int(max(meta["landmark_counts"]))
        summary["mean_landmarks"] = float(np.mean(meta["landmark_counts"]))
    if meta.get("track_features"):
        summary["peak_track_features"] = int(max(meta["track_features"]))
        summary["mean_track_features"] = float(np.mean(meta["track_features"]))
    for k in ("image", "ahrs", "laser"):
        if k in meta:
            summary[f"n_{k}"] = meta[k]

    flight = load_flight_attitude(run_dir)
    diag = load_diag_attitude(run_dir)
    att_rmse, att_series = attitude_rmse(flight, diag)
    if att_rmse is not None:
        summary["attitude_rmse_deg"] = att_rmse
        summary["attitude_n"] = int(len(att_series))
        summary["attitude_p95_deg"] = float(np.percentile(att_series, 95))

    # velocity error if body_velocity + flight ground vel available (MC only simple)
    if vel and flight:
        # skip detailed body-frame velocity for report brevity; note availability
        summary["n_odom_velocity"] = len(vel)

    vis = visual_stats(run_dir)
    summary["visual"] = vis
    summary["diag_latency"] = diag_latency(diag)
    att = "quaternion" if "Q" in exp_id.split("-")[-1] else "euler"
    # better: read run_meta
    meta_path = run_dir / "run_meta.txt"
    if meta_path.exists():
        for line in meta_path.read_text().splitlines():
            if line.startswith("attitude="):
                att = line.split("=", 1)[1].strip()
            if line.startswith("platform="):
                summary["platform"] = line.split("=", 1)[1].strip()
    summary["attitude"] = att
    summary["numerical"] = numerical_checks(run_dir, att)
    summary["mission_complete"] = "mission_done" in meta_path.read_text() if meta_path.exists() else False

    # trajectory arrays for plotting
    traj = {
        "odom": oxyz,
        "gt": gxyz,
        "err": err,
        "att_series": att_series,
        "t_odom": ks,
    }
    return summary, traj

def plot_pair(e_id, q_id, e_sum, q_sum, e_traj, q_traj):
    PLOTS.mkdir(parents=True, exist_ok=True)
    fig, axes = plt.subplots(1, 2, figsize=(10, 4.5), sharex=True, sharey=True)
    for ax, title, traj in (
        (axes[0], e_id, e_traj),
        (axes[1], q_id, q_traj),
    ):
        gt, od = traj["gt"], traj["odom"]
        if len(gt):
            ax.plot(gt[:, 0], gt[:, 1], "k-", lw=1.0, label="GT aligned")
        if len(od):
            ax.plot(od[:, 0], od[:, 1], "C0-", lw=0.8, alpha=0.85, label="odom")
        ax.set_aspect("equal", adjustable="datalim")
        ax.set_title(title)
        ax.set_xlabel("X [m]")
        ax.grid(True, alpha=0.3)
        ax.legend(loc="best", fontsize=8)
    axes[0].set_ylabel("Y [m]")
    fig.tight_layout()
    fig.savefig(PLOTS / f"{e_id}_{q_id}_xy.png", dpi=120)
    plt.close(fig)

    # position error vs sample index
    fig, ax = plt.subplots(figsize=(8, 3.5))
    for lab, traj, c in ((e_id, e_traj, "C0"), (q_id, q_traj, "C1")):
        err = traj["err"]
        if len(err):
            ax.plot(np.linalg.norm(err[:, :2], axis=1), lw=0.7, color=c, label=f"{lab} XY")
    ax.set_ylabel("XY error [m]")
    ax.set_xlabel("odom sample")
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(PLOTS / f"{e_id}_{q_id}_xy_err.png", dpi=120)
    plt.close(fig)

    # attitude error
    fig, ax = plt.subplots(figsize=(8, 3.5))
    plotted = False
    for lab, traj, c in ((e_id, e_traj, "C0"), (q_id, q_traj, "C1")):
        s = traj.get("att_series")
        if s is not None and len(s):
            ax.plot(s, lw=0.7, color=c, label=lab)
            plotted = True
    if plotted:
        ax.set_ylabel("attitude error [deg]")
        ax.set_xlabel("AHRS sample")
        ax.grid(True, alpha=0.3)
        ax.legend(fontsize=8)
        fig.tight_layout()
        fig.savefig(PLOTS / f"{e_id}_{q_id}_att_err.png", dpi=120)
    plt.close(fig)

def main():
    TABLES.mkdir(parents=True, exist_ok=True)
    PLOTS.mkdir(parents=True, exist_ok=True)
    ids = ["QUAD-E", "QUAD-Q", "FW-E", "FW-Q"]
    results = {}
    trajs = {}
    for exp in ids:
        if not (ART / exp / "events.jsonl").exists():
            print("skip missing", exp)
            continue
        summary, traj = assess_run(exp)
        results[exp] = summary
        trajs[exp] = traj
        out = TABLES / f"{exp}_assessment.json"
        out.write_text(json.dumps(summary, indent=2) + "\n")
        print(exp, json.dumps({k: summary[k] for k in summary if k not in ("visual", "diag_latency", "numerical")}, indent=2))

    if "QUAD-E" in trajs and "QUAD-Q" in trajs:
        plot_pair("QUAD-E", "QUAD-Q", results["QUAD-E"], results["QUAD-Q"], trajs["QUAD-E"], trajs["QUAD-Q"])
    if "FW-E" in trajs and "FW-Q" in trajs:
        plot_pair("FW-E", "FW-Q", results["FW-E"], results["FW-Q"], trajs["FW-E"], trajs["FW-Q"])

    (TABLES / "comparative_summary.json").write_text(json.dumps(results, indent=2) + "\n")

    # markdown table
    lines = [
        "| Aircraft | Attitude | Mission | XY RMSE [m] | Z RMSE [m] | 3D RMSE [m] | Endpoint 3D [m] | Att RMSE [deg] | Peak LM | Mean tracks | Vis total med/p95 [ms] | Numerics |",
        "|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|",
    ]
    for exp, s in results.items():
        vis = s.get("visual") or {}
        num = s.get("numerical") or {}
        att_s = f"{s.get('attitude_rmse_deg'):.2f}" if s.get("attitude_rmse_deg") is not None else "n/a"
        vis_s = "n/a"
        if vis.get("total_ms_median") is not None:
            vis_s = f"{vis['total_ms_median']:.1f}/{vis['total_ms_p95']:.1f}"
        lines.append(
            f"| {s.get('platform', exp.split('-')[0])} | {s.get('attitude')} | "
            f"{'yes' if s.get('mission_complete') else 'no'} | "
            f"{s.get('rmse_xy_m', float('nan')):.3f} | {s.get('rmse_z_m', float('nan')):.3f} | "
            f"{s.get('rmse_3d_m', float('nan')):.3f} | {s.get('endpoint_3d_m', float('nan')):.3f} | "
            f"{att_s} | {s.get('peak_landmarks', 'n/a')} | {s.get('mean_track_features', float('nan')):.1f} | "
            f"{vis_s} | {'PASS' if num.get('ok') else 'FAIL/n/a'} |"
        )
    (TABLES / "comparative_summary.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))

if __name__ == "__main__":
    main()
