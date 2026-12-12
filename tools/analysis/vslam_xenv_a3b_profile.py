#!/usr/bin/env python3
"""GT flight-profile analysis for VSLAM-XENV-A3(b) — sim-time GT_topic only."""
from __future__ import annotations

import argparse
import csv
import json
import re
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def load_csv(path: Path, cols: list[str]) -> np.ndarray:
    rows = []
    for r in csv.DictReader(path.open()):
        rows.append([float(r[c]) for c in cols])
    return np.array(rows, dtype=np.float64) if rows else np.zeros((0, len(cols)))


def dedupe_time(txyz: np.ndarray) -> np.ndarray:
    if len(txyz) == 0:
        return txyz
    order = np.argsort(txyz[:, 0])
    txyz = txyz[order]
    t, xyz = txyz[:, 0], txyz[:, 1:4]
    uniq, inv = np.unique(t, return_inverse=True)
    out = np.zeros((len(uniq), 4))
    out[:, 0] = uniq
    for i in range(len(uniq)):
        out[i, 1:4] = xyz[inv == i].mean(axis=0)
    return out


def speed_series(txyz: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    t, xyz = txyz[:, 0], txyz[:, 1:4]
    dt = np.diff(t)
    d = np.linalg.norm(np.diff(xyz, axis=0), axis=1)
    spd = d / np.maximum(dt, 1e-9)
    t_mid = 0.5 * (t[:-1] + t[1:])
    return t_mid, spd


def parse_settle_times(log_path: Path) -> list[float]:
    """ROS log seconds from 'unified SETTLED' control lines."""
    times = []
    pat = re.compile(r"\[(\d+)\.(\d+)\].*unified SETTLED")
    for line in log_path.read_text(errors="replace").splitlines():
        m = pat.search(line)
        if m:
            times.append(float(m.group(1) + "." + m.group(2)))
    return times


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", type=Path, required=True)
    ap.add_argument("-o", "--out-dir", type=Path, required=True)
    ap.add_argument("--launch-log", type=Path, default=None)
    args = ap.parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)
    gt = dedupe_time(load_csv(args.run_dir / "gt.csv", ["t", "x", "y", "z"]))
    bv = load_csv(args.run_dir / "body_vel.csv", ["t", "vx", "vy", "vz"])
    t_mid, spd = speed_series(gt)
    bvh = np.linalg.norm(bv[:, 1:3], axis=1) if len(bv) else np.zeros(0)
    cruise = spd[(spd > 1.0) & (spd < 7.0)]
    report = {
        "gt_samples": int(len(gt)),
        "sim_duration_s": float(gt[-1, 0] - gt[0, 0]) if len(gt) > 1 else 0.0,
        "path_length_m": float(np.linalg.norm(np.diff(gt[:, 1:4], axis=0), axis=1).sum()),
        "gt_speed_median_all": float(np.median(spd)) if len(spd) else 0.0,
        "gt_speed_p95": float(np.percentile(spd, 95)) if len(spd) else 0.0,
        "gt_speed_max": float(np.max(spd)) if len(spd) else 0.0,
        "gt_speed_median_sustained_1_7": float(np.median(cruise)) if len(cruise) else 0.0,
        "gt_speed_p95_sustained_1_7": float(np.percentile(cruise, 95)) if len(cruise) else 0.0,
        "body_vel_h_median": float(np.median(bvh)) if len(bvh) else 0.0,
        "body_vel_h_p95": float(np.percentile(bvh, 95)) if len(bvh) else 0.0,
        "body_vel_h_max": float(np.max(bvh)) if len(bvh) else 0.0,
        "time_base": "PointStamped header stamp on /GT_topic (sim time when use_sim_time=true)",
    }
    if args.launch_log and args.launch_log.is_file():
        report["settle_ros_times"] = parse_settle_times(args.launch_log)
    (args.out_dir / "a3_flight_profile.json").write_text(
        json.dumps(report, indent=2) + "\n"
    )
    fig, ax = plt.subplots(figsize=(12, 4))
    ax.plot(t_mid, spd, "k-", lw=0.6, label="GT |dpos/dt| horiz 3D")
    if len(bv):
        ax.plot(bv[:, 0], bvh, "C1-", lw=0.5, alpha=0.7, label="body_vel |v_xy|")
    ax.axhline(5.0, color="C2", ls="--", label="5 m/s reference")
    ax.axhline(4.5, color="C3", ls=":", label="4.5 m/s (10% band)")
    if report.get("settle_ros_times"):
        for i, st in enumerate(report["settle_ros_times"]):
            ax.axvline(st, color="gray", alpha=0.25, lw=0.8)
    ax.set_xlabel("Simulation time [s]")
    ax.set_ylabel("Speed [m/s]")
    ax.set_title("Horizontal speed profile (GT primary)")
    ax.legend(loc="upper right", fontsize=8)
    ax.grid(True, alpha=0.3)
    fig.savefig(args.out_dir / "gt_speed_profile.png", dpi=150, bbox_inches="tight")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()