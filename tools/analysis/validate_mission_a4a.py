#!/usr/bin/env python3
"""Summarize actual Webots A4a logs and generate trajectory/telemetry SVGs."""

import argparse
from bisect import bisect_left
from collections import Counter
from html import escape
import json
from math import atan2, ceil, cos, degrees, dist, hypot, radians, sin, tan
from pathlib import Path
from statistics import fmean

CASES = ("east", "north", "left30", "right30", "left65", "rectangle", "racetrack",
         "right30_repeat", "right30_realtime")
CURVED = {"left30": 30, "right30": 30, "left65": 65, "right30_repeat": 30, "right30_realtime": 30}
COMPOSITE = {"rectangle", "racetrack"}


def load(path):
    with path.open() as stream:
        return [json.loads(line) for line in stream]


def stats(values):
    values = sorted(map(abs, values))
    return tuple(round(value, 5) for value in (fmean(x * x for x in values) ** 0.5,
                                               values[ceil(0.95 * len(values)) - 1], values[-1]))


def heading_error(row):
    angle = row["attitude"][2] - row["heading_ref"]
    return degrees(atan2(sin(angle), cos(angle)))


def speed(row):
    return hypot(*row["velocity"][:2])


def analyse(name, rows):
    meta, terminal = rows[0], rows[-1]
    samples = [row for row in rows if row["record"] == "tick"]
    tracking = [row for row in samples if row["phase"] == "tracking"]
    if not tracking:
        raise ValueError(f"{name}: no active tracking")
    settled = [row for row in tracking if row["state_time"] >= tracking[0]["state_time"] + 10]
    evaluated = tracking if name in COMPOSITE else settled
    target = meta["profile"]["speed"]["target_mps"]
    dt = meta["dt"]
    events = Counter(event for row in samples for event in row["events"])
    laps = [row["state_time"] for row in samples if "lap_completed" in row["events"]]
    expected_laps = 2 if name in COMPOSITE else int(name in CURVED)
    if (terminal["status"] != "complete" or events["mission_completed"] != 1
            or len(laps) != expected_laps or events["hold_established"] != 1):
        raise ValueError(f"{name}: terminal/progression mismatch")
    timing_error = max(max(abs(row[key] - row["tick"] * dt) for key in
                           ("state_time", "guidance_time", "generation_time", "application_time",
                            "webots_time")) for row in samples)
    interval_error = max(abs(row["interval"] - dt) for row in samples[1:])
    if (timing_error > 1e-8 or interval_error > 1e-8
            or any(row["tick"] != i for i, row in enumerate(samples, 1))
            or any(row["command_age"] != 0 for row in samples)):
        raise ValueError(f"{name}: sampled boundary timing mismatch")

    def errors(group):
        return {
            "xte": stats(row["projection"]["cross_track"] for row in group),
            "speed": stats(speed(row) - target for row in group),
            "altitude": stats(row["position"][2] - row["reference"]["position"][2] for row in group),
            "heading": stats(map(heading_error, group)),
        }

    summary = errors(evaluated)
    x_limit = 2 if name in COMPOSITE else 1 if name in CURVED else 0.5
    passes = (summary["xte"][0] <= x_limit and summary["speed"][0] <= 0.5
              and summary["altitude"][0] <= 0.5 and summary["heading"][0] <= 3
              and (name not in COMPOSITE or summary["xte"][2] <= 5))
    ceiling = min(2.5, 9.81 * tan(radians(12)))
    cap = fmean(row["speed_limited"] for row in tracking)
    inner_cap = fmean(row["controller_accel_requested"] >= ceiling for row in tracking)
    print(f"{name}: tracking thresholds {'met' if passes else 'missed'} | RMS/p95/max {summary}")
    if name not in COMPOSITE:
        print(f"  full tracking: {errors(tracking)}")
    print(f"  active {tracking[0]['state_time']:.3f}–{tracking[-1]['state_time']:.3f} s; "
          f"min/mean speed {min(map(speed, tracking)):.4f}/{fmean(map(speed, evaluated)):.4f} m/s; "
          f"heading/roll/pitch peaks {max(abs(heading_error(row)) for row in tracking):.3f}/"
          f"{max(abs(degrees(row['attitude'][0])) for row in tracking):.3f}/"
          f"{max(abs(degrees(row['attitude'][1])) for row in tracking):.3f} deg")
    print(f"  velocity reference ceiling {cap:.2%}; inner accel/tilt demand over limit {inner_cap:.2%}; "
          f"laps {laps}; events {dict(events)}; timing error {max(timing_error, interval_error):.3g} s")
    braking = [row for row in samples if row["phase"] == "braking"]
    print(f"  takeoff/acquisition events {[(r['state_time'], r['events']) for r in samples if any(e in r['events'] for e in ('altitude_acquired', 'entry_acquired'))]}; "
          f"brake/hold {braking[0]['state_time']:.3f}–{terminal['time']:.3f} s, "
          f"final speed {speed(samples[-1]):.3f} m/s")
    if name in CURVED:
        radius = CURVED[name]
        radii = [hypot(row["position"][0], row["position"][1] - radius) for row in evaluated]
        lateral = measured_lateral(evaluated)
        print(f"  orbit radius mean/min/max {fmean(radii):.3f}/{min(radii):.3f}/{max(radii):.3f} m; "
              f"lateral acceleration mean abs/p95 {fmean(map(abs, lateral)):.3f}/{stats(lateral)[1]:.3f} m/s²")
    if name in COMPOSITE:
        transitions = [row["state_time"] for row in tracking
                       if "segment_entered" in row["events"]]
        changes = [row for row in tracking if near(row["state_time"], transitions, 2)]
        remaining = [row for row in tracking if not near(row["state_time"], transitions, 2)]
        straight = [row for row in remaining if abs(row["reference"]["curvature"]) < 1e-10]
        curved = [row for row in remaining if abs(row["reference"]["curvature"]) >= 1e-10]
        for label, subset in (("joins ±2 s", changes), ("straight", straight), ("curved", curved)):
            print(f"  {label}: {errors(subset)}; min speed={min(map(speed, subset)):.3f}")
    return samples


def near(value, ordered, padding):
    index = bisect_left(ordered, value - padding)
    return index < len(ordered) and ordered[index] <= value + padding


def measured_lateral(samples):
    """Differentiate GPS velocity over 0.16 s and project onto the velocity normal."""
    stride = 20
    result = []
    for a, b in zip(samples, samples[stride:]):
        elapsed = b["state_time"] - a["state_time"]
        east, north = b["velocity"][:2]
        ax, ay = ((right - left) / elapsed
                  for left, right in zip(a["velocity"][:2], b["velocity"][:2]))
        result.append((ay * east - ax * north) / hypot(east, north))
    return result


def plot(path, title, panels):
    width, panel_h = 800, 200
    height = 50 + len(panels) * panel_h
    picture = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}">',
               f'<rect width="{width}" height="{height}" fill="white"/>',
               f'<g font-family="sans-serif" fill="#203142"><text x="22" y="29" font-size="20">{escape(title)}</text>']
    colors = ("#087e8b", "#c64c22", "#6246a8")
    for i, (label, series, equal) in enumerate(panels):
        top = 48 + i * panel_h
        left, right, y_top, bottom = 65, 770, top + 28, top + 160
        all_points = [point for _, points in series for point in points]
        x0, x1 = min(p[0] for p in all_points), max(p[0] for p in all_points)
        y0, y1 = min(p[1] for p in all_points), max(p[1] for p in all_points)
        sx, sy = (right - left) / max(x1 - x0, 1e-9), (bottom - y_top) / max(y1 - y0, 1e-9)
        if equal:
            sx = sy = min(sx, sy)
        picture.extend([f'<text x="65" y="{top+17}" font-size="14">{escape(label)}</text>',
                        f'<rect x="{left}" y="{y_top}" width="{right-left}" height="{bottom-y_top}" fill="#f5f8fa"/>',
                        f'<text x="{left}" y="{bottom+15}" font-size="11">{x0:.3g} → {x1:.3g}</text>',
                        f'<text x="3" y="{y_top+12}" font-size="11">{y1:.3g}</text>',
                        f'<text x="3" y="{bottom}" font-size="11">{y0:.3g}</text>'])
        for j, (name, points) in enumerate(series):
            xs, ys = (left + right) / 2, (y_top + bottom) / 2
            points = " ".join(f"{xs + (x - (x0+x1)/2)*sx:.2f},{ys - (y - (y0+y1)/2)*sy:.2f}"
                              for x, y in points)
            color = colors[j]
            dash = ' stroke-dasharray="5 3"' if j else ''
            picture.extend([f'<polyline points="{points}" stroke="{color}" fill="none" stroke-width="1.7"{dash}/>',
                            f'<text x="{250+150*j}" y="{bottom+15}" font-size="11" fill="{color}">{escape(name)}</text>'])
    path.write_text("\n".join([*picture, "</g></svg>"]))


def charts(directory, name, all_samples):
    active = [row for row in all_samples if row["phase"] == "tracking"]
    active = active[::max(1, len(active) // 1300)] + active[-1:]
    samples = all_samples[::max(1, len(all_samples) // 1300)] + all_samples[-1:]
    xy = lambda r: tuple(r["position"][:2])
    ref = lambda r: tuple(r["reference"]["position"][:2])
    plot(directory / f"{name}-trajectory.svg", f"{name} · physical Webots tracking", [
        ("ENU trajectory (m), East horizontal and North vertical",
         [("Webots", list(map(xy, active))), ("Reference", list(map(ref, active)))], True),
    ])

    def series(group, name, field):
        return name, [(row["state_time"], field(row)) for row in group]

    plot(directory / f"{name}-telemetry.svg", f"{name} · Webots simulation time (s)", [
        ("Cross-track error (m), active interval",
         [series(active, "Tracking error", lambda r: r["projection"]["cross_track"])], False),
        ("Ground speed (m/s)",
         [series(samples, "Measured", speed),
          series(samples, "Command", lambda r: hypot(*r["command_enu"]))], False),
        ("World-up altitude (m)",
         [series(samples, "Measured", lambda r: r["position"][2]),
          series(samples, "Reference", lambda r: r["reference"]["position"][2])], False),
        ("Heading error (deg)", [series(samples, "Heading error", heading_error)], False),
        ("Body attitude (deg)",
         [series(samples, "Roll", lambda r: degrees(r["attitude"][0])),
          series(samples, "Pitch", lambda r: degrees(r["attitude"][1]))], False),
        ("Command timing (ms)",
         [series(samples, "Interval", lambda r: (r["interval"] or 0.008) * 1000),
          series(samples, "Simulation command age", lambda r: r["command_age"] * 1000)], False),
    ])


def repeatability(a, b):
    positions = [dist(left["position"], right["position"]) for left, right in zip(a, b)]
    events = [[(r["tick"], r["events"]) for r in group if r["events"]] for group in (a, b)]
    return stats(positions), len(a) - len(b), events[0] == events[1]


def check_lifecycle(logs):
    for name in ("producer", "stale", "controller", "cancelled", "competing"):
        path = logs / f"{name}.jsonl"
        if not path.exists():
            continue
        rows = load(path)
        final = rows[-1]
        if name == "competing":
            nominal = load(logs / "east.jsonl")
            if len(nominal) != len(rows) or any(a.get("position") != b.get("position")
                                                for a, b in zip(rows, nominal)):
                raise ValueError("competing ROS inputs changed the trajectory")
            print("competing: exact position trace parity with the uncontested east run")
        elif name == "cancelled":
            last = rows[-2]
            cancelled = [row for row in rows if "cancelled" in row.get("events", ())]
            if (final["status"] != "cancelled" or len(cancelled) != 1
                    or last["phase"] != "hold" or speed(last) >= 0.3
                    or last["command_body"] != [0, 0]):
                raise ValueError("the cancelled aircraft did not brake to hold")
            print(f"cancelled: {cancelled[0]['state_time']:.3f} s → hold at {final['time']:.3f} s; "
                  f"final speed {speed(last):.3f} m/s")
        elif name == "controller":
            if final["status"] != "failed" or final["cause"] != "native controller heartbeat expired":
                raise ValueError("hard controller loss was not detected independently")
            print(f"controller: {final['cause']} at {final['time']:.3f} s")
        else:
            fault = next(row for row in rows if row["record"] == "fault")
            braking = [row for row in rows if row["record"] == "fault_braking"]
            if (final["status"] != "failed" or not braking
                    or any(row["applied_body"] != [0, 0, 0] for row in [fault, *braking])
                    or not 2.99 <= final["time"] - fault["time"] <= 3.008):
                raise ValueError(f"{name}: failure did not apply a bounded zero-reference brake")
            print(f"{name}: {fault['cause']} at {fault['time']:.3f} s; zero reference through "
                  f"{final['time']:.3f} s; final speed {speed(braking[-1]):.3f} m/s")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", type=Path)
    parser.add_argument("--plots", type=Path)
    args = parser.parse_args()
    if args.plots:
        args.plots.mkdir(parents=True, exist_ok=True)
    orbit = None
    for name in CASES:
        rows = load(args.logs / f"{name}.jsonl")
        samples = analyse(name, rows)
        if name == "right30":
            orbit = samples
        elif name.startswith("right30_"):
            print(f"  vs fast original: position RMS/p95/max, tick delta, event parity "
                  f"{repeatability(orbit, samples)}")
        if args.plots and name in ("east", "right30", "rectangle", "racetrack"):
            charts(args.plots, name, samples)
    check_lifecycle(args.logs)


if __name__ == "__main__":
    main()
