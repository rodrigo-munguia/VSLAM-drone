#!/usr/bin/env python3
"""LSLAM-PERF-A2 sequential factorial replay campaign."""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
import time
from itertools import product
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
EVID = REPO / "docs/evidence/lslam_perf_a2"
SIGMA_CAM = [10.0, 20.0, 40.0]
SIGMA_A = [3.0, 1.5, 0.5]
SIGMA_ATT = [0.001, 0.01, 0.03]


def run_id(sc: float, sa: float, sat: float) -> str:
    return f"cam{sc:g}_a{sa:g}_att{sat:g}".replace(".", "p")


def write_overlay(path: Path, sc: float, sa: float, sat: float) -> None:
    doc = {
        "/EKFslam": {
            "ros__parameters": {
                "Sigma_cam_uv": sc,
                "Sigma_cam_uv_anchors": sc,
                "Sigma_a": sa,
                "Sigma_att_update": sat,
            }
        }
    }
    path.write_text(yaml.safe_dump(doc, sort_keys=False), encoding="utf-8")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--dataset", required=True)
    ap.add_argument("--max-runs", type=int, default=0, help="0 = all 27")
    ap.add_argument("--skip-completed", action="store_true", default=True)
    args = ap.parse_args()

    cfg_path = EVID / "perf_a2_replay.yaml"
    overlay_active = EVID / "_active_overlay.yaml"
    runs_dir = EVID / "runs"
    runs_dir.mkdir(parents=True, exist_ok=True)
    manifest = EVID / "results.jsonl"
    interval = json.loads((EVID / "campaign_interval.json").read_text())
    corner_t = float(interval["first_corner_acq_s"])

    combos = list(product(SIGMA_CAM, SIGMA_A, SIGMA_ATT))
    if args.max_runs > 0:
        combos = combos[: args.max_runs]

    replay_sh = REPO / "tools/rosbag_replay/replay.sh"
    done_ids = set()
    if args.skip_completed and manifest.exists():
        for line in manifest.read_text().splitlines():
            if line.strip():
                done_ids.add(json.loads(line).get("run_id"))

    for i, (sc, sa, sat) in enumerate(combos):
        rid = run_id(sc, sa, sat)
        out_dir = runs_dir / rid
        if rid in done_ids and (out_dir / "perf_a2_metrics.json").exists():
            print(f"skip {rid}", flush=True)
            continue
        out_dir.mkdir(parents=True, exist_ok=True)
        write_overlay(overlay_active, sc, sa, sat)
        cmd = [
            str(replay_sh),
            "--dataset",
            args.dataset,
            "--config",
            str(cfg_path),
            "--output-dir",
            str(out_dir),
            "--viewer",
            "none",
            "--rate",
            "1.0",
            "--ros-domain-id",
            "231",
        ]
        print(f"[{i+1}/{len(combos)}] {rid} ...", flush=True)
        t0 = time.time()
        proc = subprocess.run(cmd, cwd=str(REPO), timeout=900)
        wall = time.time() - t0
        row = {
            "run_id": rid,
            "Sigma_cam_uv": sc,
            "Sigma_a": sa,
            "Sigma_att_update": sat,
            "exit_code": proc.returncode,
            "wall_s": wall,
            "output_dir": str(out_dir),
        }
        if proc.returncode == 0:
            try:
                sys.path.insert(0, str(REPO / "tools/rosbag_replay"))
                from vslam_replay.perf_a2_eval import evaluate_run

                row["metrics"] = evaluate_run(out_dir, corner_t=corner_t)
            except Exception as exc:
                row["eval_error"] = str(exc)
        else:
            row["failed"] = True
        with manifest.open("a", encoding="utf-8") as f:
            f.write(json.dumps(row) + "\n")
        print(f"  exit={proc.returncode} wall={wall:.0f}s", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())