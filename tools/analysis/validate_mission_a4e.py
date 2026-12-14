#!/usr/bin/env python3
"""Quantify vector-slew reserve, direction lag and physical A4e trajectory evidence."""

import argparse
import json
from math import atan2, degrees, dist, hypot, radians, tan
from pathlib import Path
from statistics import fmean

from validate_mission_a4a import heading_error, plot, speed, stats
from validate_mission_a4b import raw_accel, tilt
from validate_mission_a4c import campaign_trace, percentile

CASES = ("S0", "S1", "S2", "S3", "S4", "straight", "right", "left",
         "rectangle", "racetrack", "lower", "cancelled", "S4-straight",
         "narrow-straight", "narrow-right", "narrow-left", "narrow-rectangle",
         "narrow-racetrack", "narrow-lower", "narrow-cancelled")
ORBITS = {"S0", "S1", "S2", "S3", "S4", "right", "left", "lower"}


def signed_angle(a, b):
    return atan2(a[0]*b[1] - a[1]*b[0], a[0]*b[0] + a[1]*b[1])


def reference_change(a, b, key, dt):
    """Norm and components of a finite difference in the prior vector frame."""
    start, end = a[key], b[key]
    delta = tuple((y-x)/dt for x, y in zip(start, end))
    norm = hypot(*start)
    if norm == 0:
        return hypot(*delta), hypot(*delta), 0.0
    parallel = sum(x*y for x, y in zip(start, delta))/norm
    perpendicular = (start[0]*delta[1] - start[1]*delta[0])/norm
    return hypot(*delta), parallel, perpendicular


def kinematics(rows, dt):
    for a, b in zip(rows, rows[1:]):
        ar, br = a["reference_headroom"], b["reference_headroom"]
        demand, parallel, perpendicular = reference_change(ar, br, "limited_enu", dt)
        applied, along_applied, across_applied = reference_change(a, b, "command_enu", dt)
        yield {
            "time": b["state_time"], "demand": demand, "applied": applied,
            "parallel": parallel, "perpendicular": perpendicular,
            "parallel_applied": along_applied, "perpendicular_applied": across_applied,
            "lag": degrees(signed_angle(b["command_enu"], br["limited_enu"])),
            "limited": dist(b["command_enu"], br["limited_enu"]) > 1e-6,
        }


def analyse(logs, name):
    path = logs / f"{name}.jsonl"
    with path.open() as stream:
        meta = json.loads(stream.readline())
    mean, tilt_limit, effective, rows, active = campaign_trace(logs, name)
    role = name.removeprefix("narrow-")
    settled = [r for r in active if r["state_time"] >= active[0]["state_time"]+15]
    if len(settled) < 1250:
        settled = active[-min(1250, len(active)):]
    dt = meta["dt"]
    slew = meta["reference_slew_mps2"]
    ceiling = meta["reference_ceiling_mps"]
    changes = list(kinematics(active, dt))
    steady = [c for c in changes if c["time"] >= settled[0]["state_time"]]
    reference = [r["reference_headroom"] for r in settled]
    if max(c["applied"] for c in kinematics(rows, dt)) > slew + 1e-8:
        raise ValueError(f"{name}: horizontal reference slew exceeded")
    if any(r["reference_headroom"]["trim"] != 0 for r in rows if r["phase"] in ("braking", "hold")):
        raise ValueError(f"{name}: trim remained active after braking started")
    if max(hypot(*r["command_enu"]) for r in rows) > ceiling + 1e-8:
        raise ValueError(f"{name}: reference ceiling exceeded")
    if any("overspeed_guard" in r["events"] for r in rows):
        raise ValueError(f"{name}: overspeed guard triggered")
    rates = {k: stats(c[k] for c in steady) for k in (
        "demand", "applied", "parallel", "perpendicular", "parallel_applied", "perpendicular_applied", "lag",
    )}
    reserves = {
        "reference_mps": ceiling-percentile([hypot(*d["pre_limit_enu"]) for d in reference], .95),
        "slew_mps2": slew-percentile([c["demand"] for c in steady], .95),
        "correction_mps": 1.2-percentile([abs(d["cross_track_correction"]) for d in reference], .95),
        "accel_mps2": effective-percentile([raw_accel(r) for r in settled], .95),
        "tilt_deg": tilt_limit-percentile([tilt(r["authority"]["attitude_target"]) for r in settled], .95),
    }
    print(f"  slew {slew:g}; settled vector statistics RMS/p95/max {rates}")
    print(f"  p95 reserves {reserves}; settled/full-tracking vector-slew limited "
          f"{fmean(c['limited'] for c in steady):.2%}/{fmean(c['limited'] for c in changes):.2%}; "
          f"settled correction cap {fmean(abs(d['cross_track_correction']) >= 1.2-1e-8 for d in reference):.2%}; "
          f"settled trim mean {fmean(d['trim'] for d in reference):.4f} m/s")
    if role in ORBITS:
        orbit = [tuple((r["position"][0], r["position"][1]-30)) for r in rows
                 if r["phase"] in ("accelerate", "tracking")]
        sweep = degrees(sum(signed_angle(a, b) for a, b in zip(orbit, orbit[1:])))
        radius = [hypot(r["position"][0], r["position"][1]-30) for r in settled]
        print(f"  settled radius mean {fmean(radius):.4f} m, max deviation "
              f"{max(abs(r-30) for r in radius):.4f} m; actual angle travelled before braking {sweep:.2f} deg")
    else:
        sweep = None
    brake = [r for r in rows if r["phase"] in ("braking", "hold")]
    accel = [r for r in rows if r["phase"] == "accelerate"]
    accel_long = [(speed(b)-speed(a))/(20*dt) for a, b in zip(accel, accel[20:])]
    print(f"  acceleration speed peak {max(map(speed, accel)):.4f} m/s; "
          f"0.16 s longitudinal acceleration peak {max(accel_long):.4f} m/s²; "
          f"total peak speed {max(map(speed, rows)):.4f} m/s; "
          f"brake travel {sum(dist(a['position'][:2],b['position'][:2]) for a,b in zip(brake,brake[1:])):.3f} m; "
          f"brake duration {brake[-1]['state_time']-brake[0]['state_time']:.3f} s; "
          f"brake altitude {min(r['position'][2] for r in brake):.3f}–{max(r['position'][2] for r in brake):.3f} m; "
          f"brake peak tilt {max(tilt(r['attitude']) for r in brake):.3f} deg")
    print(f"  actual ENU bounds {[(round(min(axis),3),round(max(axis),3)) for axis in zip(*(r['position'] for r in rows))]}")
    if role in ("right", "left", "rectangle", "racetrack", "lower", "straight", "cancelled"):
        with path.open() as stream:
            terminal = next(json.loads(line) for line in stream if line.startswith('{"record":"terminal",'))
        expected = "cancelled" if role == "cancelled" else "complete"
        laps = rows[-1]["laps"]
        needed = 2 if role in ("right", "left", "rectangle", "racetrack") else int(role == "lower")
        if terminal["status"] != expected or laps != needed:
            raise ValueError(f"{name}: expected {expected} and {needed} laps")
        if role in ("right", "left") and (abs(sweep) < 710 or (sweep > 0) != (role == "left")):
            raise ValueError(f"{name}: insufficient measured directed revolutions")
        if role != "cancelled":
            composite = role in ("rectangle", "racetrack")
            assessed = active if composite else settled
            cross = stats(r["projection"]["cross_track"] for r in assessed)
            altitude = stats(r["position"][2]-r["reference"]["position"][2] for r in assessed)
            target = meta["profile"]["speed"]["target_mps"]
            speed_error = stats(speed(r)-target for r in assessed)
            limits = [
                abs(mean-target) <= 0.25,
                speed_error[0] <= 0.5,
                cross[0] <= (2 if composite else 1 if role in ORBITS else 0.5),
                not composite or cross[2] <= 5,
                altitude[0] <= 0.5,
                stats(map(heading_error, assessed))[0] <= 3,
                reserves["reference_mps"] >= 0.08,
                reserves["slew_mps2"] >= 0.15*slew,
                reserves["correction_mps"] >= 0.15,
                reserves["accel_mps2"] >= 0.25,
                reserves["tilt_deg"] >= 1.5,
                fmean(c["limited"] for c in steady) < 0.01,
                fmean(d["vector_clipped"] for d in reference) < 0.01,
                fmean(abs(d["cross_track_correction"]) >= 1.2-1e-8 for d in reference) < 0.01,
                fmean(raw_accel(r) > meta["horizontal_authority"]["accel_mps2"]
                      for r in settled) < 0.01,
                fmean(hypot(*r["authority"]["accel_limited"][:2]) > 9.81*tan(radians(tilt_limit))
                      for r in settled) < 0.01,
                settled[-1]["state_time"]-settled[0]["state_time"] >= 10,
            ]
            print(f"  operational acceptance {'met' if all(limits) else 'missed'}")
    return rows, active, changes, slew, stats(r["projection"]["cross_track"] for r in settled)[0]


def graphics(folder, name, rows, active, changes):
    def reduce(group):
        return group[::max(1, len(group)//950)] + group[-1:]

    full, moving, rates = map(reduce, (rows, active, changes))
    points = lambda label, data, key, fn: (label, [(r[key], fn(r)) for r in data])
    plot(folder / f"{name}-trajectory.svg", f"{name} · native Webots ENU", [
        ("East / North (m)", [("Aircraft", [r["position"][:2] for r in moving]),
                              ("Path projection", [r["projection"]["sample"]["position"][:2] for r in moving])], True),
    ])
    plot(folder / f"{name}-telemetry.svg", f"{name} · simulation time (s)", [
        ("Requested and applied horizontal vector change (m/s²)", [
            points("Requested", rates, "time", lambda r: r["demand"]),
            points("Applied", rates, "time", lambda r: r["applied"]),
        ], False),
        ("Direction lag (deg)", [points("Requested vs applied", rates, "time", lambda r: r["lag"])], False),
        ("Requested and applied velocity components (m/s)", [
            points("Requested east", moving, "state_time", lambda r: r["reference_headroom"]["limited_enu"][0]),
            points("Applied east", moving, "state_time", lambda r: r["command_enu"][0]),
        ], False),
        ("Requested and applied north velocity (m/s)", [
            points("Requested north", moving, "state_time", lambda r: r["reference_headroom"]["limited_enu"][1]),
            points("Applied north", moving, "state_time", lambda r: r["command_enu"][1]),
        ], False),
        ("Lateral correction and cross-track error (m/s, m)", [
            points("Correction", moving, "state_time", lambda r: r["reference_headroom"]["cross_track_correction"]),
            points("Cross-track error", moving, "state_time", lambda r: r["projection"]["cross_track"]),
        ], False),
        ("Speed and braking (m/s)", [
            points("Realized speed", full, "state_time", speed),
            points("Applied magnitude", full, "state_time", lambda r: hypot(*r["command_enu"])),
            points("Trim", full, "state_time", lambda r: r["reference_headroom"]["trim"]),
        ], False),
    ])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", type=Path)
    parser.add_argument("--plots", type=Path)
    args = parser.parse_args()
    if args.plots:
        args.plots.mkdir(parents=True, exist_ok=True)
    sweep = []
    for name in CASES:
        if not (args.logs / f"{name}.jsonl").exists():
            continue
        rows, active, changes, cap, rms = analyse(args.logs, name)
        if len(name) == 2 and name in ORBITS:
            sweep.append((cap, rms))
        if args.plots and (name == "S0" or name.startswith("narrow-")):
            graphics(args.plots, name, rows, active, changes)
    if args.plots:
        plot(args.plots / "slew-ablation.svg", "R30 right orbit · 5 m/s", [
            ("Configured horizontal reference slew (m/s²) vs cross-track RMS (m)",
             [("Measured", sweep), ("RMS limit", [(cap, 1) for cap, _ in sweep])], False),
        ])


if __name__ == "__main__":
    main()
