#!/usr/bin/env python3
"""Summarize measured A4c authority, motion and actuator-command traces."""

import argparse
from collections import Counter
from math import atan, ceil, degrees, dist, hypot, radians, sqrt, tan
from pathlib import Path
from statistics import fmean

from validate_mission_a4a import heading_error, plot, speed, stats
from validate_mission_a4b import load_trace, raw_accel, slew, tilt

CASES = ("baseline", *(f"E{i}-{v}" for i in range(5) for v in (4, 5)),
         "orbit5", "orbit4", "rectangle4", "rectangle5", "north5-unified", "north5-visual", "cancelled")


def percentile(values, fraction):
    return sorted(values)[ceil(len(values)*fraction) - 1]


def campaign_trace(root, name):
    meta, rows, terminal = load_trace(root, name)
    active = [r for r in rows if r["phase"] == "tracking"]
    settled = [row for row in active if row["state_time"] - active[0]["state_time"] >= 15]
    if not settled or (len(settled) < 1250 and terminal["status"] != "complete"):
        settled = active[-min(1250, len(active)):]
        window = "last available cruise, exploratory"
    else:
        window = "settled"
    cfg = meta["horizontal_authority"]
    effective = meta["effective_horizontal_accel"]
    requested = meta["profile"]["speed"]["target_mps"]
    events = Counter(e for r in rows for e in r["events"])
    if (any(r["tick"] != i or r["command_age"] != 0 for i, r in enumerate(rows, 1))
            or events["mission_completed"] != int(terminal["status"] == "complete")
            or any(r["state_time"] != r["application_time"] for r in rows)):
        raise ValueError(f"{name}: controller boundary or completion mismatch")
    mean_speed = fmean(map(speed, settled))
    fields = {
        "cross": lambda r: r["projection"]["cross_track"],
        "speed": lambda r: speed(r) - requested,
        "altitude": lambda r: r["position"][2] - r["reference"]["position"][2],
        "heading": heading_error,
    }

    def errors(group):
        return {name: stats(fn(r) for r in group) for name, fn in fields.items()}

    def v_ref(row):
        return hypot(*(row["authority"]["v_sp"][:2] if "v_sp" in row["authority"] else row["command_enu"]))

    def limits(group):
        return [fmean(fn(r) for r in group) for fn in (
            lambda r: v_ref(r) >= meta["profile"]["speed"]["max_mps"] - 1e-6,
            lambda r: raw_accel(r) > cfg["accel_mps2"] + 1e-6,
            lambda r: hypot(*r["authority"]["accel_limited"][:2])
            > 9.81*tan(radians(cfg["tilt_deg"])) + 1e-6,
            slew,
        )]

    authorities = [r for r in rows if "authority" in r]
    transient = [r for r in authorities if r["phase"] in ("accelerate", "braking", "abort_braking")]
    demand = percentile([raw_accel(r) for r in settled], 0.95)
    reserve_bound = sqrt(max(0, effective**2 - (25/30)**2)) - 0.25
    tilts = [tilt(r["attitude"]) for r in settled]
    motors = [abs(m) for r in settled for m in r["authority"]["motors"]]
    motor_fraction = max(abs(m)/limit for r in authorities
                         for m, limit in zip(r["authority"]["motors"], r["authority"]["motor_max"]))
    measured_accel = [dist(a["velocity"][:2], b["velocity"][:2])/(20*meta["dt"])
                      for a, b in zip(settled, settled[20:])]
    braking = [r for r in rows if r["phase"] in ("braking", "abort_braking")]
    stops = rows[-1]
    transition_times = [r["state_time"] for r in active if "segment_entered" in r["events"]]
    print(f"{name}: {terminal['status']} at {terminal['time']:.3f} s; "
          f"{cfg['tilt_deg']:g} deg/{cfg['accel_mps2']:g} m/s², effective {effective:.4f}")
    print(f"  {window}: {(settled[-1]['state_time']-settled[0]['state_time']):.3f} s; "
          f"mean speed {mean_speed:.4f}; RMS/p95/max {errors(settled)}")
    print(f"  active mean/min {fmean(map(speed, active)):.4f}/{min(map(speed, active)):.4f} m/s; "
          f"RMS/p95/max {errors(active)}")
    print(f"  cap fractions velocity/accel/tilt/slew: "
          f"{[round(v, 4) for v in limits(settled)]} settled, "
          f"{[round(v, 4) for v in limits(transient)] if transient else []} accel/brake")
    print(f"  mean internal/command speed {fmean(map(v_ref, settled)):.4f} m/s; "
          f"accel demand p95 {demand:.4f}, reserve bound {reserve_bound:.4f}, "
          f"limited accel mean {fmean(hypot(*r['authority']['accel_limited'][:2]) for r in settled):.4f} m/s²")
    print(f"  realized mean/peak tilt {fmean(tilts):.3f}/{max(tilts):.3f} deg; "
          f"collective mean {fmean(r['authority']['collective'] for r in settled):.3f} rad/s; "
          f"settled motor API peak {max(motors):.3f} rad/s, full peak fraction {motor_fraction:.2%}; "
          f"GPS accel magnitude p95 {percentile(measured_accel, 0.95):.4f} m/s²")
    print(f"  events {dict(events)}; terminal speed {speed(stops):.4f} m/s; "
          f"braking from {braking[0]['state_time']:.3f} s, "
          f"{dist(braking[0]['position'][:2], stops['position'][:2]):.3f} m horizontal displacement")
    if transition_times:
        joins = [r for r in active if any(abs(r["state_time"] - t) <= 2 for t in transition_times)]
        print(f"  joins ±2 s: minimum speed {min(map(speed, joins)):.4f}, RMS/p95/max {errors(joins)}")
    if "lead" in settled[0]:
        print(f"  lead RMS/p95/max {stats(r['lead'] for r in active)}; "
              f"final schedule/commit {stops['reference']['progress']:.3f}/{stops['progress']:.3f} m; "
              f"cause {terminal['cause']}")
    return mean_speed, cfg["tilt_deg"], effective, rows, active


def charts(out, key, rows, active):
    all_rows = [r for r in rows if "authority" in r]
    sample = all_rows[::max(1, len(all_rows)//1300)] + all_rows[-1:]
    moving = active[::max(1, len(active)//1300)] + active[-1:]

    def time_series(name, group, fn):
        return name, [(r["state_time"], fn(r)) for r in group]

    plot(out / f"{key}-time.svg", f"{key} · Webots time (s)", [
        ("Horizontal flight speed (m/s)", [time_series("Measured", sample, speed),
          time_series("Demand", sample, lambda r: hypot(*(r["authority"].get("v_sp",
                                                r.get("command_enu", (0, 0)))[:2])))], False),
        ("Acceleration (m/s²)", [time_series("Pre-clamp demand", sample, raw_accel),
          time_series("After accel clamp", sample, lambda r: hypot(*r["authority"]["accel_limited"][:2]))], False),
        ("Combined tilt (deg)", [time_series("Realized", sample, lambda r: tilt(r["attitude"])),
          time_series("Target", sample, lambda r: tilt(r["authority"]["attitude_target"])),
          time_series("Demand equivalent", sample, lambda r: degrees(atan(raw_accel(r)/9.81)))], False),
        ("World-up altitude error (m) and heading error (deg)", [
          time_series("Altitude error", sample, lambda r: r["position"][2]-r["reference"]["position"][2]),
          time_series("Heading error", sample, heading_error)], False),
        ("Realized attitude (deg)", [
          time_series("Roll", sample, lambda r: degrees(r["attitude"][0])),
          time_series("Pitch", sample, lambda r: degrees(r["attitude"][1]))], False),
        ("Motor API targets (rad/s)", [
          time_series("Max magnitude", sample, lambda r: max(map(abs, r["authority"]["motors"]))),
          time_series("Collective", sample, lambda r: r["authority"]["collective"])], False),
    ])
    plot(out / f"{key}-trajectory.svg", f"{key} · Webots ENU", [
        ("East / North (m)", [
          ("Aircraft", [r["position"][:2] for r in moving]),
          ("Path projection", [r["projection"]["sample"]["position"][:2] for r in moving])], True),
    ])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", type=Path)
    parser.add_argument("--plots", type=Path)
    args = parser.parse_args()
    sweep = {}
    if args.plots:
        args.plots.mkdir(parents=True, exist_ok=True)
    for key in CASES:
        if not (args.logs / f"{key}.jsonl").exists():
            continue
        speed_mean, tilt_deg, effective, rows, active = campaign_trace(args.logs, key)
        if key.startswith("E"):
            sweep[key] = (speed_mean, tilt_deg, effective)
        if args.plots and key in ("baseline", "E2-5", "E4-5", "orbit5", "orbit4", "rectangle4", "rectangle5",
                                  "north5-unified", "cancelled"):
            charts(args.plots, key, rows, active)
    if args.plots:
        panels = []
        for index, label in ((1, "Configured tilt (deg)"), (2, "Effective acceleration (m/s²)")):
            panels.append((f"{label} vs realized steady ground speed (m/s)", [
                (f"{target} m/s target", [(sweep[f"E{i}-{target}"][index], sweep[f"E{i}-{target}"][0])
                    for i in range(5) if f"E{i}-{target}" in sweep])
                for target in (4, 5)
            ], False))
        plot(args.plots / "authority-sweep.svg", "Northbound straight flight · Webots", panels)


if __name__ == "__main__":
    main()
