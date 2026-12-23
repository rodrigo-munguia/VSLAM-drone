#!/usr/bin/env python3
"""Audit A3b Webots JSONL evidence against standalone deterministic replay."""

import argparse
from collections import Counter
from dataclasses import asdict
import json
from math import ceil, degrees, dist
from pathlib import Path
from statistics import fmean

from validate_fixed_wing_a2a import _geodesic, _inspect
from webot_package.fixed_wing_guidance import update
from webot_package.fixed_wing_mission import WORLD_ROOT, decision_record, load_run
from webot_package.fixed_wing_model import Config, step

ROOT = WORLD_ROOT.parents[2]
DOCS = ROOT / "docs/fixtures/vslam-mission-a3b"
EXAMPLES = ROOT / "docs/contracts/examples"
PROFILE = EXAMPLES / "fw-forward.profile.json"
RECTANGLE = EXAMPLES / "earth-rectangle.mission.json"
DEFAULT = "earth_aerial.wbt"
EXTENDED = "earth_aerial_a3d0_380_extended.wbt"
CASES = {
    "rectangle15": (RECTANGLE, PROFILE, DEFAULT, 2),
    "racetrack15": (EXAMPLES / "earth-racetrack.mission.json", PROFILE, DEFAULT, 2),
    "rectangle20": (RECTANGLE, DOCS / "fw-20.profile.json", "earth_aerial_probe_20.wbt", 2),
    "altitude": (DOCS / "altitude.mission.json", PROFILE, EXTENDED, 0),
    "circuit25": (DOCS / "circuit-25.mission.json", DOCS / "fw-25.profile.json", EXTENDED, 2),
}


def rows(path):
    with path.open(encoding="utf-8") as stream:
        yield from map(json.loads, stream)


def json_value(value):
    return json.loads(json.dumps(value))


def require(condition, message):
    if not condition:
        raise ValueError(message)


def plot(path, name, reference, actual, axes):
    width, height = 680, 355
    x, y = axes
    points = reference + actual
    bounds = [(min(p[axis] for p in points), max(p[axis] for p in points)) for axis in axes]
    (xmin, xmax), (ymin, ymax) = bounds
    sx, sy = 580 / max(1, xmax - xmin), 248 / max(1, ymax - ymin)
    if axes == (0, 1):
        sx = sy = min(sx, sy)
    cx, cy = (xmin + xmax) / 2, (ymin + ymax) / 2

    def coordinates(point):
        return 340 + (point[x] - cx) * sx, 183 - (point[y] - cy) * sy

    def polyline(points):
        return " ".join(f"{px:.2f},{py:.2f}" for px, py in map(coordinates, points))

    start_x, start_y = coordinates(actual[0])
    vertical = "North" if y == 1 else "Altitude (vertical scale expanded)"
    path.write_text(f'''<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" role="img">
<title>{name} reference and actual Webots trajectory</title>
<rect width="100%" height="100%" fill="#fff"/>
<g font-family="sans-serif" fill="#182a42">
<text x="28" y="28" font-size="20">{name} · Webots read-back vs compiled reference</text>
<text x="28" y="51" font-size="13">{vertical} (m) ↑</text>
<rect x="28" y="57" width="624" height="254" fill="#f6f8fa" stroke="#cad4de"/>
<polyline points="{polyline(actual)}" fill="none" stroke="#13758a" stroke-width="2.6"/>
<polyline points="{polyline(reference)}" fill="none" stroke="#ce511d" stroke-width="1.6" stroke-dasharray="5 3"/>
<circle cx="{start_x:.2f}" cy="{start_y:.2f}" r="4" fill="#182a42"/>
<text x="28" y="333" font-size="13">East (m) →</text>
<text x="148" y="333" font-size="13" fill="#13758a">━━ Webots</text>
<text x="258" y="333" font-size="13" fill="#ce511d">┄┄ Reference</text>
<text x="395" y="333" font-size="13">● Entry</text>
</g></svg>''', encoding="utf-8")


def inspect(log, case, plots):
    mission, profile, world, laps = case
    stream = rows(log)
    metadata = next(stream)
    run = load_run(mission, profile, WORLD_ROOT / world, Config(**metadata["aircraft"]))
    expected = run.initial
    snapshot = expected.tracking.snapshot
    require(metadata == json_value(run.metadata()), f"{log}: metadata changed")
    actual, cross, altitude, airspeed, bank, stall, load = ([] for _ in range(7))
    events, limitations = Counter(), Counter()
    position_error = orientation_error = clock_error = previous_progress = 0.0
    lap_times = []
    terminal = None
    for tick, row in enumerate(stream):
        if row["record"] == "mission_terminal":
            terminal = row
            break
        command = expected.command if tick else None
        if tick:
            snapshot = step(run.plan.aircraft, snapshot.state, command)
            expected = update(run.plan, snapshot, expected.progress)
        require(row["record"] == "mission_tick" and row["tick"] == tick
                and row["model"] == json_value(asdict(snapshot))
                and row["command"] == (asdict(command) if command else None)
                and row["guidance"] == json_value(decision_record(expected)),
                f"{log}: replay or sequence mismatch at tick {tick}")
        state = snapshot.state
        pose = row["webots_position"]
        matrix = [value for matrix_row in snapshot.orientation for value in matrix_row]
        position_error = max(position_error, dist(state.position, pose),
                             dist(state.position, row["applied_position"]))
        orientation_error = max(orientation_error, _geodesic(matrix, row["webots_orientation"]))
        clock_error = max(clock_error, abs(row["webots_time_s"] - state.time_s),
                          abs(row["webots_time_s"] - tick * run.plan.aircraft.step_s))
        require(state.airspeed > 0 and snapshot.stall_margin_ok, f"{log}: envelope at {tick}")
        tracking = expected.tracking
        require(expected.progress.committed_s >= previous_progress, f"{log}: reversed progress")
        previous_progress = expected.progress.committed_s
        actual.append(pose)
        cross.append(abs(tracking.projection.cross_track))
        altitude.append(abs(tracking.altitude_error))
        airspeed.append(state.airspeed)
        bank.append(abs(degrees(state.bank)))
        stall.append(snapshot.stall_ratio)
        load.append(snapshot.effective_load)
        events.update(expected.events)
        limitations.update(snapshot.limitations)
        if "lap_completed" in expected.events:
            lap_times.append(round(row["webots_time_s"], 3))
    require(terminal and terminal["status"] == "complete" and not next(stream, None)
            and terminal["last_valid_tick"] == len(actual) - 1
            and terminal["last_valid_state"] == json_value(asdict(snapshot.state))
            and expected.progress.status == "complete" and expected.command is None
            and events["mission_completed"] == 1 and events["lap_completed"] == laps
            and expected.progress.completed_laps == laps, f"{log}: terminal/lap mismatch")
    require(position_error <= 1e-5 and orientation_error <= 1e-5 and clock_error <= 1e-8,
            f"{log}: pose/time parity failed")
    rms_x, rms_z = (fmean(value ** 2 for value in data) ** 0.5 for data in (cross, altitude))
    require(rms_x <= 3 and max(cross) <= 8 and rms_z <= 0.5, f"{log}: tracking envelope failed")
    bounds = [(min(axis), max(axis)) for axis in zip(*actual)]
    require(max(abs(value) for pair in bounds[:2] for value in pair) + 4 < run.half_width,
            f"{log}: tracking left the supported site")
    clearance = bounds[2][0] - 22.073 - 4
    require(clearance > 0, f"{log}: observed path below conservative height screen")
    print(f"{log.stem}: {len(actual) - 1} steps, {snapshot.state.time_s:.3f} s; "
          f"lap times {lap_times}, events {dict(events)}")
    print(f"  pose {position_error:.3g} m / {orientation_error:.3g} rad; clock {clock_error:.3g} s")
    print(f"  RMS/max XTE {rms_x:.6f}/{max(cross):.6f} m; "
          f"RMS/max altitude error {rms_z:.6f}/{max(altitude):.6f} m")
    print(f"  airspeed {min(airspeed):.3f}–{max(airspeed):.3f} m/s; bank {max(bank):.3f} deg; "
          f"min stall ratio {min(stall):.3f}; max load {max(load):.3f}; model flags {dict(limitations)}")
    print(f"  ENU bounds {[(round(a, 3), round(b, 3)) for a, b in bounds]}; clearance ≥ {clearance:.3f} m")
    if plots:
        length = run.plan.path.length
        count = ceil(length)
        reference = [run.plan.path.evaluate(length * (i / count)).position for i in range(count + 1)]
        plot(plots / f"{log.stem}.svg", log.stem, reference, actual[::8] + actual[-1:],
             (0, 2) if log.stem == "altitude" else (0, 1))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", type=Path)
    parser.add_argument("--plots", type=Path)
    args = parser.parse_args()
    if args.plots:
        args.plots.mkdir(parents=True, exist_ok=True)
    for name, case in CASES.items():
        inspect(args.logs / f"{name}.jsonl", case, args.plots)
    _inspect(args.logs / "east.jsonl", "east")
    cancelled = args.logs / "cancelled.jsonl"
    if cancelled.exists():
        *ticks, final = rows(cancelled)
        require(final["status"] == "cancelled" and final["last_valid_tick"] == ticks[-1]["tick"]
                and final["last_valid_state"] == ticks[-1]["model"]["state"]
                and all("mission_completed" not in row["guidance"]["events"] for row in ticks[1:]),
                "cancellation did not retain the final committed airborne state")
        print(f"cancelled: retained tick {final['last_valid_tick']}; {final['cause']}")


if __name__ == "__main__":
    main()
