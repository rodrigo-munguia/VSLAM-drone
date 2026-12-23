#!/usr/bin/env python3
"""Compare actual A4a/A4b Webots authority traces and generate SVG diagnostics."""

import argparse
from collections import Counter
from math import acos, cos, degrees, dist, hypot, radians, tan
from pathlib import Path
from statistics import fmean

from validate_mission_a4a import heading_error, load, plot, speed, stats
from webot_package.mission_contract import load_mission
from webot_package.mission_geometry import compile_mission
from webot_package.unified_position_control import K_POS_XY, K_VEL_XY


def load_trace(root, name):
    raw = load(root / f"{name}.jsonl")
    controls = {row["time"]: row for row in raw if row["record"] == "authority"}
    rows = [row for row in raw if row["record"] == "tick"]
    terminal = [row for row in raw if row["record"] == "terminal"]
    if len(terminal) != 1:
        raise ValueError(f"{name}: expected one terminal record")
    for row in rows:
        if "authority" not in row and row["state_time"] in controls:
            row["authority"] = controls[row["state_time"]]
    return raw[0], rows, terminal[0]


def planned(row):
    return row["reference"]


def raw_accel(row):
    if "v_sp" not in row["authority"]:
        return row["controller_accel_requested"]
    return hypot(*(a + K_VEL_XY*(s-v) for a, s, v in
                   zip(planned(row)["acceleration"][:2], row["authority"]["v_sp"], row["velocity"])))


def tilt(attitude):
    return degrees(acos(max(-1, min(1, cos(attitude[0])*cos(attitude[1])))))


def slew(row):
    act = row["authority"]
    return dist(act["attitude_target"], act["attitude_slewed"]) > 1e-8


def report(name, group):
    metadata, rows, terminal = group
    target = metadata["profile"]["speed"]["target_mps"]
    cruise = [row for row in rows if row["phase"] == "tracking"]
    settled = [row for row in cruise if row["state_time"] - cruise[0]["state_time"] >= 10]
    if not settled:
        raise ValueError(f"{name}: no settled samples")
    dt = metadata["dt"]
    timing = max(abs(row["state_time"] - row["tick"]*dt) for row in rows)
    stamps = ("guidance_time", "generation_time", "application_time", "webots_time")
    if (any(row["tick"] != i for i, row in enumerate(rows, 1)) or timing > 1e-8
            or any(row["command_age"] != 0 or any(row[key] != row["state_time"] for key in stamps)
                   for row in rows)
            or any(planned(row)["sequence"] != row["tick"] or planned(row)["time"] != row["state_time"]
                   for row in rows if "lead" in row)):
        raise ValueError(f"{name}: tick sequence or timestamp mismatch")
    events = Counter(event for row in rows for event in row["events"])
    if events["mission_completed"] != (terminal["status"] == "complete"):
        raise ValueError(f"{name}: completion event count mismatch")
    xte = stats(row["projection"]["cross_track"] for row in settled)
    speed_error = stats(speed(row) - target for row in settled)
    altitude = stats(row["position"][2] - planned(row)["position"][2] for row in settled)
    yaw = stats(map(heading_error, settled))
    print(f"{name}: {terminal['status']} at {terminal['time']:.3f} s; {terminal['cause']}")
    print(f"  cruise {cruise[0]['state_time']:.3f}–{cruise[-1]['state_time']:.3f} s; "
          f"speed mean {fmean(map(speed, settled)):.4f} m/s settled, "
          f"{fmean(map(speed, cruise)):.4f} m/s full; full min {min(map(speed, cruise)):.4f} m/s")
    print(f"  settled RMS/p95/max: XTE {xte}, speed {speed_error}, altitude {altitude}, heading {yaw}")
    print(f"  full cruise RMS/p95/max: XTE {stats(r['projection']['cross_track'] for r in cruise)}, "
          f"speed {stats(speed(r)-target for r in cruise)}")
    limit = 9.81*tan(radians(12))
    print(f"  settled raw accel >2.5 {fmean(raw_accel(r)>2.5 for r in settled):.1%}, "
          f"tilt bound demand {fmean(raw_accel(r)>limit for r in settled):.1%}; "
          f"attitude slew active {fmean(map(slew, settled)):.1%}")
    peak, max_ratio = max((abs(m), abs(m)/limit) for row in rows
                          for m, limit in zip(row["authority"]["motors"], row["authority"]["motor_max"]))
    print(f"  realized tilt mean/peak {fmean(tilt(r['attitude']) for r in settled):.3f}/"
          f"{max(tilt(r['attitude']) for r in cruise):.3f} deg; peak API motor target "
          f"{peak:.3f} rad/s ({max_ratio:.2%} of rating); events {dict(events)}")
    if "lead" in cruise[0]:
        vectors = [dist(planned(r)["velocity"], r["velocity"]) for r in settled]
        print(f"  full cruise lead {stats(r['lead'] for r in cruise)}, "
              f"position {stats(dist(planned(r)['position'], r['position']) for r in cruise)}, "
              f"settled velocity-vector {stats(vectors)}")
        print(f"  feedforward max {max(hypot(*planned(r)['acceleration'][:2]) for r in cruise):.4f} m/s²; "
              f"collective-limit hits {sum(r['authority']['collective_limited'] for r in rows)}")
        velocity_error = []
        derivative_error = []
        for a, b, c in zip(cruise, cruise[1:], cruise[2:]):
            p0, p1, p2 = map(planned, (a, b, c))
            for field, exact, result in (("position", "velocity", velocity_error),
                                         ("velocity", "acceleration", derivative_error)):
                estimate = tuple((y-x)/(2*dt) for x, y in zip(p0[field], p2[field]))
                result.append(dist(estimate, p1[exact]))
        print(f"  discrete reference derivative max {max(velocity_error):.3g} m/s / "
              f"{max(derivative_error):.3g} m/s²; "
              f"committed final {rows[-1]['progress']:.3f}, last scheduled {planned(rows[-1])['progress']:.3f} m")
    measured = [tuple((right - left)/(20*dt) for left, right in
                      zip(a["velocity"][:2], b["velocity"][:2]))
                for a, b in zip(settled, settled[20:])]
    if measured:
        print(f"  GPS-derived horizontal acceleration magnitude RMS/p95/max "
              f"{stats(hypot(*vector) for vector in measured)} m/s² (0.16 s difference)")
    return cruise


def charts(out, name, rows, cruise):
    active = cruise[::max(1, len(cruise)//1150)]
    decimated = rows[::max(1, len(rows)//1150)]
    series = lambda label, group, field: (label, [(r["state_time"], field(r)) for r in group])
    fixture = Path(__file__).resolve().parents[2] / "docs/fixtures/vslam-mission-a4a"
    mission = load_mission(fixture / f"{name.removesuffix('-u')}.mission.json")
    authored = compile_mission(mission).paths[0]
    plot(out / f"{name}-trajectory.svg", f"{name} · authored geometry and physical Webots", [
        ("ENU East / North (m)", [
            ("Aircraft", [r["position"][:2] for r in active]),
            ("Timed reference", [planned(r)["position"][:2] for r in active]),
            ("Authored path", [authored.evaluate(authored.length * (i / 600)).position[:2]
                              for i in range(601)]),
        ], True),
    ])
    plot(out / f"{name}-authority.svg", f"{name} · physics time (s)", [
        ("Cross-track / along-track (m)", [
            series("Cross-track", active, lambda r: r["projection"]["cross_track"]),
            series("Along-track lead", active, lambda r: r["lead"]),
        ], False),
        ("Horizontal speed (m/s)", [
            series("Measured", decimated, speed),
            series("Reference", decimated, lambda r: hypot(*planned(r)["velocity"][:2])),
            series("Velocity demand", decimated, lambda r: hypot(*r["authority"]["v_sp"][:2])),
        ], False),
        ("Acceleration demand and norm-limited acceleration (m/s²)", [
            series("Demand", decimated, raw_accel),
            series("Norm-limited", decimated, lambda r: hypot(*r["authority"]["accel_limited"][:2])),
            series("Feedforward", decimated, lambda r: hypot(*planned(r)["acceleration"][:2])),
        ], False),
        ("Position feedback (m/s), velocity feedback and feedforward (m/s²)", [
            series("Position feedback", decimated, lambda r: K_POS_XY*dist(planned(r)["position"][:2],
                                                                         r["position"][:2])),
            series("Velocity feedback", decimated, lambda r: K_VEL_XY*dist(r["authority"]["v_sp"][:2],
                                                                         r["velocity"][:2])),
            series("Feedforward", decimated, lambda r: hypot(*planned(r)["acceleration"][:2])),
        ], False),
        ("Roll and pitch (deg)", [
            series("Realized roll", decimated, lambda r: degrees(r["attitude"][0])),
            series("Realized pitch", decimated, lambda r: degrees(r["attitude"][1])),
            series("Combined target", decimated, lambda r: tilt(r["authority"]["attitude_target"])),
        ], False),
        ("Requested roll and pitch after attitude conversion (deg)", [
            series("Roll", decimated, lambda r: degrees(r["authority"]["attitude_target"][0])),
            series("Pitch", decimated, lambda r: degrees(r["authority"]["attitude_target"][1])),
        ], False),
        ("Altitude (m) and heading error (deg)", [
            series("Altitude error", decimated, lambda r: planned(r)["position"][2]-r["position"][2]),
            series("Heading error", decimated, heading_error),
        ], False),
        ("Signed motor API target magnitudes (rad/s)", [
            series("Maximum magnitude", decimated, lambda r: max(map(abs, r["authority"]["motors"]))),
            series("Collective", decimated, lambda r: r["authority"]["collective"]),
        ], False),
        ("Scheduled and committed progress (m)", [
            series("Scheduled", decimated, lambda r: planned(r)["progress"]),
            series("Committed", decimated, lambda r: r["progress"]),
            series("Events", [r for r in rows if r["events"]], lambda r: r["progress"]),
        ], False),
    ])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", type=Path)
    parser.add_argument("--plots", type=Path)
    args = parser.parse_args()
    if args.plots:
        args.plots.mkdir(parents=True, exist_ok=True)
    east = None
    for name in ("east-v", "east-u", "north-v", "north-u", "left30-v", "left30-u", "right30-u", "east-realtime"):
        group = load_trace(args.logs, name)
        cruise = report(name, group)
        if name == "east-u":
            east = group[1]
        if name == "east-realtime":
            print(f"  repeat: samples {len(east)}/{len(group[1])}, peak sequence-aligned position delta "
                  f"{max(dist(a['position'], b['position']) for a, b in zip(east, group[1])):.6g} m")
        if args.plots and name in ("east-u", "north-u", "left30-u", "right30-u"):
            charts(args.plots, name, group[1], cruise)


if __name__ == "__main__":
    main()
