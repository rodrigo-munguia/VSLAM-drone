#!/usr/bin/env python3
"""GT vs LocalSLAM XY plot for VSLAM-XENV-A3 evidence."""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from a3c_analyze_ate import associate, load_xyz, yaw_xy_align


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", type=Path, required=True)
    ap.add_argument("--align-sec", type=float, default=15.0)
    ap.add_argument("-o", "--out", type=Path, default=None)
    args = ap.parse_args()
    d = args.run_dir
    gt = load_xyz(d / "gt.csv")
    odom = load_xyz(d / "odom.csv")
    if len(gt) == 0 or len(odom) == 0:
        raise SystemExit("missing gt.csv or odom.csv")
    e, g = associate(odom, gt, 0.15)
    _, align = yaw_xy_align(e[: min(len(e), 200)], g[: min(len(g), 200)])
    yaw = align["yaw"]
    c, s = np.cos(yaw), np.sin(yaw)
    R = np.array([[c, -s], [s, c]])
    o_xy = odom[:, 1:3].copy()
    o_xy = (R @ o_xy.T).T + np.array([align["tx"], align["ty"]])

    fig, ax = plt.subplots(figsize=(9, 9))
    ax.plot(gt[:, 1], gt[:, 2], "k-", lw=1.5, label="GT (Webots)")
    ax.plot(o_xy[:, 0], o_xy[:, 1], "C0-", lw=1.0, alpha=0.85, label="LocalSLAM (aligned)")
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("East [m]")
    ax.set_ylabel("North [m]")
    ax.set_title("Zaca B1 — GT vs LocalSLAM")
    ax.legend(loc="best")
    ax.grid(True, alpha=0.3)
    out = args.out or (d / "trajectory_gt_vs_local.png")
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=150, bbox_inches="tight")
    print(out)


if __name__ == "__main__":
    main()