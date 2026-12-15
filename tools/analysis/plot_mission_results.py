#!/usr/bin/env python3
"""Plot common exports without reading any native records."""

import argparse
import json
from pathlib import Path

from validate_mission_a4a import plot

PHASES = {name: index for index, name in enumerate((
    "initialization", "entry_acquisition", "acceleration", "moving_tracking",
    "stop_approach", "braking", "stationary_settling", "stationary_hold",
    "heading_preparation", "terminal_hold", "terminal", "unknown",
))}


def load_states(path, stride=30):
    with path.open() as stream:
        rows = [json.loads(line) for i, line in enumerate(stream) if i % stride == 0]
        if not rows or any(r["version"] != 1 or r["record"] != "state" for r in rows):
            raise ValueError("expected V1 common state records")
    return rows


def timeline(path):
    with path.open() as stream:
        return [(t, PHASES[r["phase"]]) for line in stream for r in [json.loads(line)]
                if r["record"] == "interval" for t in (r["start_s"], r["end_s"])]


def points(rows, label, field):
    return label, [(r["simulation_time_s"], field(r)) for r in rows]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("multirotor", "multirotor-intervals", "fixed-wing", "fixed-wing-intervals",
                "inclined", "mixed", "mixed-intervals", "output"):
        parser.add_argument(f"--{key}", required=True, type=Path)
    args = parser.parse_args()
    mc, fw, incline, mixed = map(load_states, (args.multirotor,args.fixed_wing,args.inclined,args.mixed))
    args.output.mkdir(parents=True, exist_ok=True)
    same_route = [(mc,"Physical multirotor"),(fw,"Kinematic fixed wing")]
    plot(args.output/"same-mission.svg", "Common trajectory · Earth rectangle", [
        ("Actual ENU path (m). East on X, north on Y",
         [(label,[r["position_enu_m"][:2] for r in rows]) for rows,label in same_route], True),
        ("Ground-horizontal speed (m/s) over native simulation seconds",
         [points(rows,label,lambda r:r["ground_horizontal_mps"]) for rows,label in same_route],False),
        ("World-up altitude (m) over native simulation seconds",
         [points(rows,label,lambda r:r["position_enu_m"][2]) for rows,label in same_route],False),
        ("Phase code. 0 Init · 1 Acquire · 2 Accelerate · 3 Track · 5 Brake · 9 Hold · 10 Terminal",
         [("Physical multirotor",timeline(args.multirotor_intervals)),
          ("Kinematic fixed wing",timeline(args.fixed_wing_intervals))],False),
    ])
    plot(args.output/"mixed-and-inclined.svg", "Common states · mixed action and fixed-wing climb/descent", [
        ("Mixed block progress (m). Includes stationary actions",
         [points(mixed,"Local committed",lambda r:r["progression"]["committed_m"]),
          points(mixed,"Cumulative",lambda r:r["progression"]["cumulative_committed_m"])],False),
        ("Mixed phase. 3 Track · 4 Approach · 6 Settle · 7 Hover · 8 Align · 9 Hold",
         [("Native phase mapping",timeline(args.mixed_intervals))],False),
        ("Inclined airspeed and ground speed (m/s) over native simulation seconds",
         [points(incline,"Model air-total",lambda r:r["airspeed_mps"]),
          points(incline,"Ground-horizontal",lambda r:r["ground_horizontal_mps"])],False),
        ("Inclined world-up altitude (m) over native simulation seconds",
         [points(incline,"Committed Z",lambda r:r["position_enu_m"][2])],False),
    ])


if __name__ == "__main__":
    main()
