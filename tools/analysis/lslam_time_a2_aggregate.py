#!/usr/bin/env python3
"""Aggregate LSLAM-TIME-A2 raw runs into BASELINE_METRICS.csv rows."""
from __future__ import annotations

import argparse
import csv
import json
import statistics
from pathlib import Path


def load_json(p: Path) -> dict:
    if not p.is_file():
        return {}
    with p.open(encoding="utf-8") as f:
        return json.load(f)


def load_ate(p: Path) -> dict:
    if not p.is_file():
        return {}
    with p.open(encoding="utf-8") as f:
        return json.load(f)


def proc_stats(csv_path: Path) -> dict:
    if not csv_path.is_file():
        return {}
    cpus, rss = [], []
    with csv_path.open() as f:
        r = csv.DictReader(f)
        for row in r:
            try:
                if int(row.get("localslam_pid") or 0) > 0:
                    cpus.append(float(row["localslam_cpu"]))
                    rss.append(int(row["localslam_rss_kb"]))
            except (KeyError, ValueError):
                pass
    if not cpus:
        return {}
    cpus_sorted = sorted(cpus)
    p95_i = min(len(cpus_sorted) - 1, int(0.95 * len(cpus_sorted)))
    return {
        "localslam_cpu_mean": statistics.mean(cpus),
        "localslam_cpu_p95": cpus_sorted[p95_i],
        "localslam_rss_peak_kb": max(rss),
        "localslam_rss_mean_kb": statistics.mean(rss),
    }


def pred_pct_truncated(pred: dict) -> float:
    req = float(pred.get("cum_requested_wall_s") or 0)
    trunc = float(pred.get("cum_cap_truncated_s") or 0)
    if req <= 0:
        return 0.0
    return 100.0 * trunc / req


def row_from_run(run_dir: Path, experiment: str) -> dict:
    meta = {}
    meta_path = run_dir / "run_meta.txt"
    if meta_path.is_file():
        for line in meta_path.read_text().splitlines():
            if "=" in line:
                k, v = line.split("=", 1)
                meta[k] = v
    td = load_json(run_dir / "time_diag_summary.json")
    pred = td.get("prediction", {})
    pol = td.get("polling", {})
    comp = td.get("compute_ms", {})
    vis = comp.get("visual", {})
    frame = td.get("modalities", {}).get("frame", {})
    att = td.get("modalities", {}).get("attitude", {})
    ate = load_ate(run_dir / "ate_summary.json")
    ps = proc_stats(run_dir / "proc_samples.csv")
    wall = meta.get("wall_clock_sec", "")
    return {
        "run_id": run_dir.name,
        "experiment": experiment,
        "plan": meta.get("plan", ""),
        "time_diag": meta.get("LSLAM_TIME_DIAG", ""),
        "contention": meta.get("LSLAM_TIME_A2_CONTENTION", "none"),
        "mission_done": meta.get("mission_done_marker", ""),
        "wall_clock_sec": wall,
        "cum_requested_wall_s": pred.get("cum_requested_wall_s", ""),
        "cum_applied_pred_s": pred.get("cum_applied_pred_s", ""),
        "cum_cap_truncated_s": pred.get("cum_cap_truncated_s", ""),
        "cap_trunc_pct_of_requested": f"{pred_pct_truncated(pred):.4f}" if pred else "",
        "cap_activations": pred.get("cap_activations", ""),
        "gate_throttled": pred.get("gate_throttled", ""),
        "pred_executed": pred.get("pred_executed", ""),
        "empty_polls": pol.get("empty_polls", ""),
        "frame_received": frame.get("received", ""),
        "frame_consumed": frame.get("consumed", ""),
        "frame_overwritten": frame.get("overwritten", ""),
        "att_received": att.get("received", ""),
        "att_consumed": att.get("consumed", ""),
        "visual_ms_mean": vis.get("mean", ""),
        "visual_ms_p95": vis.get("p95", ""),
        "visual_ms_max": vis.get("max", ""),
        "ate_xy_rmse_m": ate.get("ate_xy_rmse_m", ate.get("rmse_xy_m", ""))
        or (ate.get("localslam_aligned") or {}).get("ate_rmse_xy", ""),
        "ate_z_rmse_m": ate.get("ate_z_rmse_m", ate.get("rmse_z_m", ""))
        or (ate.get("localslam_aligned") or {}).get("ate_rmse_z", ""),
        "final_drift_m": ate.get("final_trans_error_m", "")
        or (ate.get("localslam_aligned") or {}).get("final_err_xy", ""),
        **ps,
    }


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--raw-root", type=Path, required=True)
    p.add_argument("--map", type=Path, help="CSV: run_id,experiment")
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()
    exp_map: dict[str, str] = {}
    if args.map and args.map.is_file():
        with args.map.open() as f:
            for row in csv.DictReader(f):
                exp_map[row["run_id"]] = row["experiment"]
    rows = []
    for run_dir in sorted(args.raw_root.iterdir()):
        if not run_dir.is_dir():
            continue
        meta_path = run_dir / "run_meta.txt"
        if not meta_path.is_file():
            continue
        meta_txt = meta_path.read_text()
        if "mission_done_marker=1" not in meta_txt:
            continue
        exp = exp_map.get(run_dir.name, run_dir.name.split("_")[0])
        rows.append(row_from_run(run_dir, exp))
    if not rows:
        print("no runs found", file=__import__("sys").stderr)
        return 1
    fieldnames = list(rows[0].keys())
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fieldnames)
        w.writeheader()
        w.writerows(rows)
    print(f"wrote {len(rows)} rows to {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())