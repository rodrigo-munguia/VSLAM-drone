#!/usr/bin/env python3
"""Check FW-A3b self-contained native flight evidence and plot A7 exports."""
import argparse
import json
from math import atan2, degrees, dist, hypot, sqrt
from pathlib import Path
from statistics import fmean

from validate_mission_a4a import plot


def read(log):
    with log.open() as f:
        header = json.loads(next(f))
        rows = [json.loads(line) for line in f]
    terminal = rows.pop()
    assert terminal["record"] == "mission_terminal" and terminal["status"] == "complete"
    assert terminal["last_valid_tick"] == rows[-1]["tick"]
    assert all(r["tick"] == i and r["time_error_s"] <= 1e-8 and r["position_error_m"] <= 1e-5
               and r["orientation_error_rad"] <= 1e-5 and r["model"]["stall_margin_ok"]
               for i, r in enumerate(rows))
    assert sum(r["guidance"]["events"].count("mission_completed") for r in rows) == 1
    return header, rows, terminal


def summarize(log, expected_ground=None, expected_crab=None):
    metadata, rows, terminal = read(log)
    windy = "disturbance" in metadata
    tracking = [r for r in rows if r["guidance"]["progress"]["status"] == "active"]
    xte = [r["guidance"]["tracking"]["projection"]["cross_track"] for r in tracking]
    altitude = [r["guidance"]["tracking"]["altitude_error"] for r in tracking]
    ground = [hypot(*r["model"]["ground_velocity"][:2]) for r in rows]
    bank = [abs(degrees(r["model"]["state"]["bank"])) for r in rows]
    assert all(r["model"]["state"]["airspeed"] == 15 for r in rows)
    result = {
        "native_ticks": len(rows), "terminal_time_s": rows[-1]["webots_time_s"],
        "ground_speed_min_max_mps": [min(ground), max(ground)],
        "max_abs_bank_deg": max(bank), "minimum_stall_ratio": min(r["model"]["stall_ratio"] for r in rows),
        "xte_rms_m": sqrt(fmean(x*x for x in xte)), "xte_max_m": max(map(abs, xte)),
        "altitude_rms_m": sqrt(fmean(x*x for x in altitude)),
        "completed_laps": rows[-1]["guidance"]["progress"]["completed_laps"],
        "status": terminal["status"],
    }
    if windy:
        result["crab_range_deg"] = [func(degrees(r["wind"]["crab_rad"]) for r in rows) for func in (min,max)]
        result["wind_vector_residual_mps"] = max(dist(
            [a+w for a, w in zip(r["wind"]["air_velocity_enu_mps"], r["wind"]["wind_enu_mps"])],
            r["model"]["ground_velocity"]) for r in rows)
        assert result["wind_vector_residual_mps"] <= 1e-8
    if expected_ground is not None:
        assert max(abs(g-expected_ground) for g in ground) <= 1e-8
        assert max(abs(r["wind"]["crab_rad"]-expected_crab) for r in rows) <= 1e-8
        assert result["xte_rms_m"] <= .1
    else:
        assert result["completed_laps"] == 2
        assert result["xte_rms_m"] <= 5 and result["xte_max_m"] <= 12 and result["altitude_rms_m"] <= .5
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    out, runs = args.output, args.runs
    out.mkdir(parents=True, exist_ok=True)
    logs = {name: runs/f"{name}.jsonl" for name in
            ("calm-before", "calm-after", "explicit-zero", "head", "tail", "cross", "wind-rectangle", "wind-repeat")}
    assert logs["calm-after"].read_bytes() == logs["explicit-zero"].read_bytes()
    with logs["calm-before"].open("rb") as before, logs["calm-after"].open("rb") as after:
        old, new = json.loads(next(before)), json.loads(next(after))
        old["environment"] = new["environment"]
        assert old == new and before.read() == after.read()
    assert logs["wind-rectangle"].read_bytes() == logs["wind-repeat"].read_bytes()
    straight_cross = sqrt(15 ** 2-4 ** 2)
    results = {name: summarize(logs[name], *expectation) for name, expectation in (
        ("calm-after", ()), ("head", (11,0)), ("tail",(19,0)),
        ("cross",(straight_cross,atan2(4,straight_cross))), ("wind-rectangle",()))}
    for name in ("calm-after", "wind-rectangle"):
        motion = json.loads((runs/f"{name}.motion.json").read_text())
        stats = motion["windows"]["moving_tracking"]
        results[name]["a7_30hz"] = stats["relative_by_hz"]["30"]
        results[name]["a7_attitude"] = {key: stats["metrics"][key] for key in ("roll_deg","pitch_deg","heading_deg")}
    (out/"runtime-summary.json").write_text(json.dumps(results, indent=2, allow_nan=False)+"\n")
    series = [(name, json.loads((runs/f"{name}.series.json").read_text())) for name in ("calm-after","wind-rectangle")]
    def time_field(field):
        return [(name, [(r["time_s"],r[field]) for r in rows[::4] if r.get(field) is not None])
                for name,rows in series]
    plot(out/"calm-and-wind.svg", "Rectangle · calm versus 4 m/s east wind", [
        ("Committed ENU trajectory (m), east horizontal and north vertical",
         [(name,[r["p"][:2] for r in rows[::4]]) for name,rows in series], True),
        ("Ground-horizontal speed (m/s), simulation seconds", time_field("ground_speed_mps"),False),
        ("Body heading (deg), wrapped", time_field("heading_deg"),False),
        ("Ground course (deg), wrapped", time_field("course_deg"),False),
        ("Body roll (deg)", time_field("roll_deg"),False),
        ("Euler pitch (deg)", time_field("pitch_deg"),False),
    ])


if __name__ == "__main__":
    main()
