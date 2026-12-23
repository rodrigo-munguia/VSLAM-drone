#!/usr/bin/env python3
"""Static validation: Isaac B1 YAML → Webots pointa plan + footprint (VSLAM-XENV-A3)."""
from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
REF = Path("/home/rmung/DEV/projects/uav_accelerator/ros2_ws/src/uav_slam/config/experiments/plans/zaca_benchmark_b1_rectangle_70m.yaml")
PLAN = ROOT / "config/missions/legacy/control_plan_zaca_b1_rectangle_70m.txt"
TERRAIN = ROOT / "src/webot_package/worlds/zaca/zaca_terrain.json"
META = ROOT / "src/webot_package/worlds/zaca/world_generation_meta.json"


def plan_n_to_pointa_y(north_m: float) -> float:
    return -north_m


def parse_control_plan(path: Path) -> list[tuple[float, float, float, float]]:
    wps = []
    for line in path.read_text().splitlines():
        line = line.split("#", 1)[0].strip()
        if not line.startswith("pointa,"):
            continue
        parts = line.split(",")
        wps.append(tuple(float(x) for x in parts[1:5]))
    return wps


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--ref", type=Path, default=REF)
    ap.add_argument("--plan", type=Path, default=PLAN)
    ap.add_argument("-o", "--json-out", type=Path, default=None)
    args = ap.parse_args()

    ref = yaml.safe_load(args.ref.read_text())
    ref_wps = []
    for step in ref["steps"]:
        if "waypoint" in step:
            ref_wps.append(tuple(float(x) for x in step["waypoint"]))

    plan_wps = parse_control_plan(args.plan)
    if len(plan_wps) != len(ref_wps):
        print(f"error: waypoint count plan={len(plan_wps)} ref={len(ref_wps)}", file=sys.stderr)
        return 1

    terrain = json.loads(TERRAIN.read_text())
    meta = json.loads(META.read_text())
    spawn_z = float(meta["spawn_m"][2])
    rows = []
    ok = True
    for i, (rw, pw) in enumerate(zip(ref_wps, plan_wps), start=1):
        east, north, up, yaw = rw
        mx, my, mz, myaw = pw
        exp_mx, exp_my = east, plan_n_to_pointa_y(north)
        web_e, web_n = east, north
        ok &= abs(mx - exp_mx) < 1e-6 and abs(my - exp_my) < 1e-6
        ok &= abs(mz - up) < 1e-6 and abs(myaw - yaw) < 1e-6
        gps_z = spawn_z + mz
        rows.append(
            {
                "idx": i,
                "ref_east_m": east,
                "ref_north_m": north,
                "ref_up_m": up,
                "ref_yaw_deg": yaw,
                "webots_east_m": web_e,
                "webots_north_m": web_n,
                "plan_mx": mx,
                "plan_my": my,
                "plan_mz": mz,
                "plan_yaw": myaw,
                "expected_gps_z_webots": gps_z,
            }
        )

    # Footprint vs allowed flight area (terrain ENU bbox from manifest)
    ent_e = terrain["entrance"]["local_xy_m"][0]
    ent_n = terrain["entrance"]["local_xy_m"][1]
    for r in rows:
        te = ent_e + r["ref_east_m"]
        tn = ent_n + r["ref_north_m"]
        r["terrain_east_m"] = te
        r["terrain_north_m"] = tn

    print("| # | Ref E,N,Up | Webots E,N | pointa mx,my,mz | gps_z |")
    print("|---|------------|------------|-----------------|-------|")
    for r in rows:
        print(
            f"| {r['idx']} | ({r['ref_east_m']:.0f},{r['ref_north_m']:.0f},{r['ref_up_m']:.0f}) "
            f"| ({r['webots_east_m']:.0f},{r['webots_north_m']:.0f}) "
            f"| ({r['plan_mx']:.0f},{r['plan_my']:.0f},{r['plan_mz']:.0f}) "
            f"| {r['expected_gps_z_webots']:.2f} |"
        )

    out = {
        "reference_yaml": str(args.ref),
        "control_plan": str(args.plan),
        "spawn_z_webots_m": spawn_z,
        "altitude_semantics": "mz is home-relative up; gps_z = spawn_z + mz (not terrain AGL constant)",
        "y_negation": "plan_my = -ref_north_m",
        "waypoints_match": ok,
        "rows": rows,
    }
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(out, indent=2) + "\n")
        print(f"wrote {args.json_out}")

    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())