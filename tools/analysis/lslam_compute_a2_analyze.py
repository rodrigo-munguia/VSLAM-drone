#!/usr/bin/env python3
"""Summarize LSLAM-COMPUTE-A2 run artifacts for REPORT tables."""
from __future__ import annotations

import argparse
import csv
import json
import statistics
from pathlib import Path


def load_json(p: Path) -> dict:
    if not p.is_file():
        return {}
    return json.loads(p.read_text())


def meta_dict(p: Path) -> dict:
    out = {}
    if p.is_file():
        for line in p.read_text().splitlines():
            if "=" in line and not line.startswith(" "):
                k, v = line.split("=", 1)
                out[k] = v
    return out


def proc_stats(csv_path: Path, t_min: float, t_max: float) -> dict:
    if not csv_path.is_file():
        return {}
    cpus, rss = [], []
    with csv_path.open() as f:
        r = csv.DictReader(f)
        for row in r:
            try:
                wt = float(row["wall_t"])
                if wt < t_min or wt > t_max:
                    continue
                if int(row.get("localslam_pid") or 0) <= 0:
                    continue
                cpus.append(float(row["localslam_cpu"]))
                rss.append(int(row["localslam_rss_kb"]))
            except (KeyError, ValueError):
                pass
    if not cpus:
        return {}
    cpus_s = sorted(cpus)
    p95_i = min(len(cpus_s) - 1, int(0.95 * len(cpus_s)))
    return {
        "n_samples": len(cpus),
        "cpu_mean": statistics.mean(cpus),
        "cpu_p95": cpus_s[p95_i],
        "rss_peak_kb": max(rss),
        "rss_mean_kb": statistics.mean(rss),
    }


def pidstat_top_threads(csv_path: Path, t_min: float, t_max: float, top_n: int = 8) -> list:
    if not csv_path.is_file():
        return []
    by_tid: dict[str, list[float]] = {}
    with csv_path.open() as f:
        r = csv.DictReader(f)
        for row in r:
            try:
                wt = float(row["wall_t"])
                if wt < t_min or wt > t_max:
                    continue
                tid = row["tid"]
                by_tid.setdefault(tid, []).append(float(row["pcpu"]))
            except (KeyError, ValueError):
                pass
    rows = []
    for tid, vals in by_tid.items():
        rows.append((statistics.mean(vals), max(vals), tid))
    rows.sort(reverse=True)
    return rows[:top_n]


def gt_sim_duration(run_dir: Path) -> float:
    gt = run_dir / "gt.csv"
    if not gt.is_file():
        return 0.0
    ts = []
    with gt.open() as f:
        r = csv.DictReader(f)
        for row in r:
            ts.append(float(row["t"]))
    if len(ts) < 2:
        return 0.0
    return max(ts) - min(ts)


def summarize(run_dir: Path) -> dict:
    meta = meta_dict(run_dir / "run_meta.txt")
    td = load_json(run_dir / "time_diag_summary.json")
    ate = load_json(run_dir / "ate_summary.json")
    t_min = float(meta.get("mission_active_wall_t_min") or 0)
    t_max = float(meta.get("mission_active_wall_t_max") or 1e18)
    ps = proc_stats(run_dir / "proc_samples.csv", t_min, t_max)
    threads = pidstat_top_threads(run_dir / "pidstat_threads.csv", t_min, t_max)
    sim_s = gt_sim_duration(run_dir)
    wall_active = max(0.0, t_max - t_min) if t_max < 1e17 else float(meta.get("wall_clock_sec") or 0)
    cpu_proxy = ps.get("cpu_mean", 0.0)
    frames = (td.get("modalities") or {}).get("frame", {}).get("consumed") or 0
    vis = (td.get("compute_ms") or {}).get("visual") or {}
    b3e = td.get("temporal_b3e") or {}
    b3e2 = td.get("temporal_b3e2c") or {}
    b3d = td.get("temporal_b3d") or {}
    b2 = td.get("temporal_b2") or {}
    out = td.get("output") or {}
    la = ate.get("localslam_aligned") or {}
    proc_delta = meta.get("proc_stat_delta") or ""
    proc_user_sys = {}
    proc_parts: dict[str, str] = {}
    if "|" in proc_delta:
        for part in proc_delta.split("|"):
            if "=" in part:
                k, v = part.split("=", 1)
                proc_parts[k.strip()] = v.strip()
        try:
            utime = int(proc_parts.get("utime_delta", 0))
            stime = int(proc_parts.get("stime_delta", 0))
            hz = int(meta.get("proc_clock_hz") or 100)
            cpu_s = (utime + stime) / hz
            proc_user_sys = {
                "container_cpu_seconds_delta": cpu_s,
                "cpu_seconds_per_sim_second": cpu_s / sim_s if sim_s > 0 else None,
                "cpu_seconds_per_visual_frame": cpu_s / frames if frames else None,
            }
        except ValueError:
            pass
    return {
        "run_id": run_dir.name,
        "opencv_threads_reported": meta.get("opencv_threads_mechanism", ""),
        "mission_done": meta.get("mission_done_marker", ""),
        "wall_clock_sec": meta.get("wall_clock_sec", ""),
        "mission_active_wall_s": wall_active,
        "sim_duration_s": sim_s,
        "rtf": sim_s / wall_active if wall_active > 0 else None,
        "proc": ps,
        "proc_user_sys": proc_user_sys,
        "top_threads_mean_pcpu": [
            {"tid": t[2], "mean_pcpu": t[0], "max_pcpu": t[1]} for t in threads
        ],
        "visual_ms_mean": vis.get("mean"),
        "visual_ms_p95": vis.get("p95"),
        "visual_ms_max": vis.get("max"),
        "visual_n": vis.get("n"),
        "ekf_step_ms_mean": (td.get("compute_ms") or {}).get("ekf_step", {}).get("mean"),
        "regular_cycles": b3e2.get("regular_ekf_cycles_completed"),
        "odom_publish": out.get("odom_publish"),
        "frames_consumed": frames,
        "computational_overwrite": b3d.get("computational_overwrite"),
        "meas_late": b2.get("meas_late"),
        "state_age_ns_max_ms": (b3e2.get("state_age_ns_max") or 0) / 1e6,
        "propagation_failure": b3e.get("propagation_failure"),
        "cum_integrated_physical_s": b3e.get("cum_integrated_physical_s"),
        "cum_requested_physical_s": b3e.get("cum_requested_physical_s"),
        "ate_xy_aligned": la.get("ate_rmse_xy"),
        "ate_z_aligned": la.get("ate_rmse_z"),
        "final_xy_aligned": la.get("final_err_xy"),
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dirs", nargs="+", type=Path)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    rows = [summarize(Path(d)) for d in args.run_dirs]
    args.out.write_text(json.dumps(rows, indent=2) + "\n")
    print(json.dumps(rows, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())