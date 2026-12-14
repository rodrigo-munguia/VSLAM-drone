#!/usr/bin/env python3
"""Validate and plot native Webots reference headroom and slew measurements."""

import argparse
from json import loads
from math import dist, hypot
from pathlib import Path
from statistics import fmean

from validate_mission_a4a import plot, speed
from validate_mission_a4b import raw_accel, tilt
from validate_mission_a4c import campaign_trace, percentile

CASES = ("baseline", "H0", "H1", "H2", "H3", "H2-orbit", "H3-orbit",
         "H2-rectangle", "H3-rectangle", "H3-lower", "cancelled")


def analyse(root, name):
    mean, _, accel, rows, active = campaign_trace(root, name)
    if name == "baseline":
        return mean, rows, active
    settled = [r for r in active if r["state_time"] >= active[0]["state_time"] + 15]
    if not settled:
        raise ValueError(f"{name}: no settled clock window")
    with (root / f"{name}.jsonl").open() as stream:
        meta = loads(stream.readline())
    ceiling = meta["reference_ceiling_mps"]
    target = meta["profile"]["speed"]["target_mps"]
    diagnostics = [r["reference_headroom"] for r in settled]
    pre_limit = [hypot(*d["pre_limit_enu"]) for d in diagnostics]
    post_limit = [hypot(*d["limited_enu"]) for d in diagnostics]
    accel_reserve = accel - percentile([raw_accel(r) for r in settled], .95)
    tilt_reserve = (meta["horizontal_authority"]["tilt_deg"]
                    - percentile([tilt(r["authority"]["attitude_target"]) for r in settled], .95))
    vector_reserve = ceiling - percentile(pre_limit, .95)
    guard_events = sum("overspeed_guard" in r["events"] for r in rows)
    if any(hypot(*r["command_enu"]) > ceiling + 1e-8 for r in rows):
        raise ValueError(f"{name}: applied velocity exceeds reference ceiling")
    if any(r["reference_headroom"]["trim"] != 0
           for r in rows if r["phase"] in ("braking", "hold")):
        raise ValueError(f"{name}: speed trim remained active during braking")
    print(f"  target {target:g}, ceiling {ceiling:g}, empirical equilibrium ceiling "
          f"{0.7825*ceiling:.4f}, peak measured speed {max(map(speed, rows)):.4f} m/s; guard events {guard_events}")
    print(f"  trim mean/p95 {fmean(d['trim'] for d in diagnostics):.4f}/"
          f"{percentile([d['trim'] for d in diagnostics], .95):.4f} m/s; "
          f"combined pre/post p95 {percentile(pre_limit, .95):.4f}/{percentile(post_limit, .95):.4f} m/s")
    print(f"  p95 reserves velocity {vector_reserve:.4f} m/s, acceleration {accel_reserve:.4f} m/s², "
          f"target tilt {tilt_reserve:.4f} deg")
    for label, group in (("settled", settled), ("full tracking", active)):
        reference = [r["reference_headroom"] for r in group]
        fractions = [
            fmean(d["trim_clamped"] for d in reference),
            fmean(d["vector_clipped"] for d in reference),
            fmean(dist(r["command_enu"], d["limited_enu"]) > 1e-6 for r, d in zip(group, reference)),
            fmean(abs(d["cross_track_correction"]) >= 1.2-1e-8 for d in reference),
        ]
        print(f"  {label} fractions trim/vector/vector-slew/lateral correction limited "
              f"{[round(value, 4) for value in fractions]}")
    if "orbit" in name or "lower" in name:
        radius = [hypot(r["position"][0], r["position"][1]-30) for r in settled]
        required_slew = target/30 * fmean(hypot(*r["command_enu"]) for r in settled)
        print(f"  radius mean/min/max {fmean(radius):.3f}/{min(radius):.3f}/{max(radius):.3f} m; "
              f"nominal rotating-reference slew {required_slew:.3f} m/s² vs 0.85 m/s² cap")
    braking = [r for r in rows if r["phase"] in ("braking", "hold")]
    travel = sum(dist(a["position"][:2], b["position"][:2]) for a, b in zip(braking, braking[1:]))
    print(f"  brake duration {braking[-1]['state_time']-braking[0]['state_time']:.3f} s, "
          f"travel {travel:.3f} m at initial ground speed {speed(braking[0]):.4f} m/s")
    print(f"  occupied ENU bounds {[(round(min(axis), 3), round(max(axis), 3)) for axis in zip(*(r['position'] for r in rows))]}")
    return mean, rows, active


def graphics(directory, name, rows, active):
    flown = active[::max(1, len(active)//1000)] + active[-1:]
    full = rows[::max(1, len(rows)//1000)] + rows[-1:]

    def series(label, group, field):
        return label, [(r["state_time"], field(r)) for r in group]

    plot(directory / f"{name}-telemetry.svg", f"{name} · native Webots time (s)", [
        ("Horizontal velocity and trim (m/s)", [
            series("Measured speed", full, speed),
            series("Applied reference", full, lambda r: hypot(*r["command_enu"])),
            series("Tangential trim", full, lambda r: r["reference_headroom"]["trim"]),
        ], False),
        ("Combined reference before and after magnitude clamp (m/s)", [
            series("Before", flown, lambda r: hypot(*r["reference_headroom"]["pre_limit_enu"])),
            series("After", flown, lambda r: hypot(*r["reference_headroom"]["limited_enu"])),
        ], False),
        ("Reference slew deficit (m/s)", [
            series("Post-clamp / applied", full, lambda r: dist(r["reference_headroom"]["limited_enu"],
                                                               r["command_enu"])),
        ], False),
        ("Horizontal acceleration demand (m/s²)", [series("Raw demand", full, raw_accel)], False),
        ("Combined realized and target tilt (deg)", [
            series("Realized", full, lambda r: tilt(r["attitude"])),
            series("Target", full, lambda r: tilt(r["authority"]["attitude_target"])),
        ], False),
        ("Active cross-track error (m)", [
            series("Tracking error", flown, lambda r: r["projection"]["cross_track"]),
        ], False),
    ])
    plot(directory / f"{name}-path.svg", f"{name} · Webots ENU", [
        ("East / North (m)", [
            ("Aircraft", [r["position"][:2] for r in flown]),
            ("Path sample", [r["projection"]["sample"]["position"][:2] for r in flown]),
        ], True),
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
        mean, rows, active = analyse(args.logs, name)
        if name in ("H0", "H1", "H2", "H3"):
            sweep.append((5.5 + .5*int(name[1]), mean))
        if args.plots and name in ("H2", "H2-orbit", "H3-orbit", "H2-rectangle", "H3-lower", "cancelled"):
            graphics(args.plots, name, rows, active)
    if args.plots:
        plot(args.plots / "headroom-sweep.svg", "E3 · 5 m/s requested Webots North flight", [
            ("Reference ceiling (m/s) / measured or empirical speed (m/s)", [
                ("Measured", sweep), ("Empirical ceiling", [(cap, 0.7825*cap) for cap, _ in sweep]),
                ("Mission target", [(cap, 5) for cap, _ in sweep]),
            ], False),
        ])


if __name__ == "__main__":
    main()
