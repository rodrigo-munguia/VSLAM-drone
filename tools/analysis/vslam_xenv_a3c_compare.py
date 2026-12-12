#!/usr/bin/env python3
"""Compare A3b vs A3c vs Isaac flight profiles (VSLAM-XENV-A3c Part E)."""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def load_gt(path: Path) -> np.ndarray:
    rows = []
    for r in csv.DictReader(path.open()):
        rows.append([float(r["t"]), float(r["x"]), float(r["y"]), float(r["z"])])
    return np.array(rows, dtype=np.float64)


def metrics(gt: np.ndarray) -> dict:
    t, xyz = gt[:, 0], gt[:, 1:4]
    dt = np.diff(t)
    d = np.linalg.norm(np.diff(xyz, axis=0), axis=1)
    spd = d / np.maximum(dt, 1e-9)
    t_mid = 0.5 * (t[:-1] + t[1:])
    cruise = spd[(spd > 1.0) & (spd < 7.0)]
    return {
        "path_length_m": float(d.sum()),
        "sim_duration_s": float(t[-1] - t[0]),
        "gt_speed_median_all": float(np.median(spd)),
        "gt_speed_p95": float(np.percentile(spd, 95)),
        "gt_speed_max": float(np.max(spd)),
        "gt_speed_p95_sustained_1_7": float(np.percentile(cruise, 95)) if len(cruise) else 0.0,
        "fraction_4p5_5p5": float(np.mean((spd >= 4.5) & (spd <= 5.5))),
        "t_mid": t_mid,
        "spd": spd,
    }


def load_ate(path: Path) -> dict:
    if not path.is_file():
        return {}
    return json.loads(path.read_text())


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--a3b-gt", type=Path, required=True)
    ap.add_argument("--a3c-gt", type=Path, required=True)
    ap.add_argument("--isaac-audit", type=Path, required=True)
    ap.add_argument("--a3b-ate", type=Path, default=None)
    ap.add_argument("--a3c-ate", type=Path, default=None)
    ap.add_argument("-o", "--out-dir", type=Path, required=True)
    args = ap.parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)

    m_b = metrics(load_gt(args.a3b_gt))
    m_c = metrics(load_gt(args.a3c_gt))
    isaac_audit = json.loads(args.isaac_audit.read_text())

    compare = {
        "a3b": {k: m_b[k] for k in m_b if k not in ("t_mid", "spd")},
        "a3c": {k: m_c[k] for k in m_c if k not in ("t_mid", "spd")},
        "isaac_rectangle_cruise": isaac_audit["isaac"]["rectangle_cruise"],
        "isaac_rectangle_span_s": isaac_audit["isaac"]["rectangle_span_s"],
        "a3b_rectangle_cruise": isaac_audit["webots_a3b"]["rectangle_cruise"],
        "a3c_ate": load_ate(args.a3c_ate) if args.a3c_ate else {},
        "a3b_ate": load_ate(args.a3b_ate) if args.a3b_ate else {},
    }
    (args.out_dir / "flight_compare.json").write_text(json.dumps(compare, indent=2) + "\n")

    fig, ax = plt.subplots(figsize=(12, 4))
    ax.plot(m_b["t_mid"], m_b["spd"], label="A3b (9 wp)", lw=0.7)
    ax.plot(m_c["t_mid"], m_c["spd"], label="A3c (5 wp)", lw=0.7)
    ax.axhline(5.0, color="C2", ls="--")
    ax.set_xlabel("Sim time [s]")
    ax.set_ylabel("GT speed [m/s]")
    ax.set_title("Webots B1: nine-waypoint vs corner-only")
    ax.legend()
    ax.grid(True, alpha=0.3)
    fig.savefig(args.out_dir / "a3b_vs_a3c_speed.png", dpi=150, bbox_inches="tight")
    plt.close(fig)

    print(json.dumps(compare, indent=2))


if __name__ == "__main__":
    main()