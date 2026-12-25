#!/usr/bin/env python3
"""Assess A8 LocalSLAM vs aligned GT from observe events.jsonl."""
from __future__ import annotations
import argparse, json, math
from pathlib import Path
import numpy as np

def load_events(path: Path):
    truth, aligned, odom = [], [], []
    meta = {}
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
            elif kind in ("enable", "enabled", "reference"):
                meta[kind] = row
            elif kind == "landmarks":
                meta.setdefault("landmark_counts", []).append(int(row.get("n", 0) or 0))
            elif kind == "tracks":
                meta.setdefault("track_features", []).append(int(row.get("features", 0) or 0))
    return truth, aligned, odom, meta

def match_errors(gt_series, odom):
    if not gt_series or not odom:
        return np.empty((0, 3))
    ks = np.asarray([g[0] for g in gt_series], dtype=np.float64)
    gxyz = np.asarray([g[1] for g in gt_series], dtype=np.float64)
    oks = np.asarray([o[0] for o in odom], dtype=np.float64)
    oxyz = np.asarray([o[1] for o in odom], dtype=np.float64)
    # Keep odom inside GT span
    m = (oks >= ks[0]) & (oks <= ks[-1])
    oks, oxyz = oks[m], oxyz[m]
    idx = np.searchsorted(ks, oks, side="left")
    idx = np.clip(idx, 1, len(ks) - 1)
    t0, t1 = ks[idx - 1], ks[idx]
    w = np.where(t1 > t0, (oks - t0) / (t1 - t0), 0.0)
    gt = (1.0 - w)[:, None] * gxyz[idx - 1] + w[:, None] * gxyz[idx]
    return oxyz - gt

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dir", type=Path)
    ap.add_argument("-o", "--out", type=Path, default=None)
    args = ap.parse_args()
    truth, aligned, odom, meta = load_events(args.run_dir / "events.jsonl")
    gt_series = aligned if len(aligned) > 10 else truth
    err = match_errors(gt_series, odom)
    summary = {
        "n_truth": len(truth),
        "n_aligned": len(aligned),
        "gt_series": "aligned" if gt_series is aligned else "truth",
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
    if meta.get("landmark_counts"):
        summary["peak_landmarks"] = int(max(meta["landmark_counts"]))
    if meta.get("track_features"):
        summary["peak_track_features"] = int(max(meta["track_features"]))
        summary["mean_track_features"] = float(np.mean(meta["track_features"]))
    # visual profile timing if present
    visual = args.run_dir / "visual.csv"
    if visual.is_file():
        import csv
        with visual.open() as f:
            rows = list(csv.DictReader(f))
        summary["visual_profile_rows"] = len(rows)
        for key in ("comp_ms", "dt_ms", "ms"):
            if rows and key in rows[0]:
                vals = [float(r[key]) for r in rows if r.get(key)]
                if vals:
                    summary[f"visual_{key}_median"] = float(np.median(vals))
                    summary[f"visual_{key}_p95"] = float(np.percentile(vals, 95))
                break
    out = args.out or (args.run_dir / "assessment.json")
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))

if __name__ == "__main__":
    main()
