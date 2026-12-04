#!/usr/bin/env python3
"""Sample CPU% and RSS for LocalSLAM component_container + Webots during A2 runs."""
from __future__ import annotations

import argparse
import csv
import os
import subprocess
import time
from pathlib import Path


def find_pids(pattern: str) -> list[int]:
    try:
        out = subprocess.check_output(
            ["pgrep", "-f", pattern], text=True, stderr=subprocess.DEVNULL
        )
    except subprocess.CalledProcessError:
        return []
    return [int(x) for x in out.split() if x.strip().isdigit()]


def ps_stats(pid: int) -> tuple[float, int]:
    """Return (cpu_percent since last sample approximate via ps, rss_kb)."""
    try:
        line = subprocess.check_output(
            ["ps", "-o", "%cpu=", "-o", "rss=", "-p", str(pid)],
            text=True,
            stderr=subprocess.DEVNULL,
        ).strip()
        parts = line.split()
        if len(parts) >= 2:
            return float(parts[0]), int(parts[1])
    except (subprocess.CalledProcessError, ValueError):
        pass
    return 0.0, 0


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--interval", type=float, default=2.0)
    p.add_argument("--stop-file", type=Path, default=Path("/tmp/lslam_time_a2_recorder_stop"))
    p.add_argument("--max-sec", type=float, default=7200.0)
    args = p.parse_args()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    with args.out.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "wall_t",
                "localslam_pid",
                "localslam_cpu",
                "localslam_rss_kb",
                "webots_pid",
                "webots_cpu",
                "webots_rss_kb",
                "launch_pid",
                "launch_cpu",
                "launch_rss_kb",
            ]
        )
        while time.time() - t0 < args.max_sec:
            if args.stop_file.exists():
                break
            ls_pids = find_pids("component_container.*quad_experiment")
            wb_pids = find_pids("webots-bin")
            launch_pids = find_pids("quad_experiment.launch.py")
            ls_pid = ls_pids[0] if ls_pids else 0
            wb_pid = wb_pids[0] if wb_pids else 0
            lp_pid = launch_pids[0] if launch_pids else 0
            ls_cpu, ls_rss = ps_stats(ls_pid) if ls_pid else (0.0, 0)
            wb_cpu, wb_rss = ps_stats(wb_pid) if wb_pid else (0.0, 0)
            lp_cpu, lp_rss = ps_stats(lp_pid) if lp_pid else (0.0, 0)
            w.writerow(
                [
                    f"{time.time() - t0:.3f}",
                    ls_pid,
                    f"{ls_cpu:.1f}",
                    ls_rss,
                    wb_pid,
                    f"{wb_cpu:.1f}",
                    wb_rss,
                    lp_pid,
                    f"{lp_cpu:.1f}",
                    lp_rss,
                ]
            )
            f.flush()
            time.sleep(args.interval)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())