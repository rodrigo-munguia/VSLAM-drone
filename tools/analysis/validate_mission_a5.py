#!/usr/bin/env python3
"""Summarize physical tangent-heading flight and compare fixed-heading runs."""

import argparse
from html import escape
from math import atan2, cos, degrees, dist, hypot, radians, sin
from pathlib import Path
from statistics import fmean

from validate_mission_a4a import plot, speed, stats
from validate_mission_a4b import load_trace, raw_accel, tilt
from validate_mission_a4c import percentile
from validate_mission_a4e import kinematics

CASES = ("aligned", "offset", "H0", "H1", "straight", "right", "left",
         "rectangle", "racetrack", "lower", "fixed", "cancelled", "right-realtime", "right-gyro")
ORBITS = {"H0", "H1", "right", "left", "lower", "fixed", "right-realtime", "right-gyro"}
COMPOSITE = {"rectangle", "racetrack"}
BASELINES = {"straight": "narrow-straight", "right": "narrow-right", "left": "narrow-left",
             "rectangle": "narrow-rectangle", "racetrack": "narrow-racetrack", "lower": "narrow-lower"}


def wrap(angle):
    return atan2(sin(angle), cos(angle))


def forward_velocity(row):
    """Yaw-only horizontal components in the measured heading frame."""
    east, north = row["velocity"][:2]
    heading = row["attitude"][2]
    return cos(heading)*east + sin(heading)*north, -sin(heading)*east + cos(heading)*north


def beta(row):
    forward, left = forward_velocity(row)
    return degrees(atan2(left, forward))


def heading_error(row):
    return degrees(wrap(row["heading_ref"] - row["attitude"][2]))


def heading_rates(rows):
    for a, b in zip(rows, rows[1:]):
        yield (b["state_time"], degrees(wrap(b["attitude"][2]-a["attitude"][2])
                                        /(b["state_time"]-a["state_time"])))


def metrics(rows):
    moving = [r for r in rows if speed(r) >= 2]
    return {
        "cross": stats(r["projection"]["cross_track"] for r in rows),
        "altitude": stats(r["position"][2] - r["reference"]["position"][2] for r in rows),
        "heading": stats(map(heading_error, rows)),
        "speed_mean": fmean(map(speed, rows)),
        "forward_mean": fmean(forward_velocity(r)[0] for r in moving),
        "lateral": stats(forward_velocity(r)[1] for r in moving),
        "beta": stats(map(beta, moving)),
        "forward_fraction": fmean(forward_velocity(r)[0] > 0 for r in moving),
        "roll": stats(degrees(r["attitude"][0]) for r in rows),
        "pitch": stats(degrees(r["attitude"][1]) for r in rows),
        "tilt": stats(tilt(r["attitude"]) for r in rows),
    }


def report(name, group):
    meta, rows, terminal = group
    if any(row["tick"] != index or row["command_age"] != 0
           or abs(row["state_time"] - index * meta["dt"]) > 1e-8
           for index, row in enumerate(rows, 1)):
        raise ValueError(f"{name}: missing, duplicate or late tick")
    if sum("mission_completed" in row["events"] for row in rows) != int(terminal["status"] == "complete"):
        raise ValueError(f"{name}: completion event count disagrees with terminal status")
    active = [r for r in rows if r["phase"] == "tracking"]
    settled = [r for r in active if r["state_time"]-active[0]["state_time"] >= 15]
    assessed = active if name in COMPOSITE else settled
    if not assessed:
        raise ValueError(f"{name}: no evaluation window")
    result = metrics(assessed)
    target = meta["profile"]["speed"]["target_mps"]
    error = stats(speed(r)-target for r in assessed)
    cmd = [degrees(r["yaw_command"]) for r in settled]
    body = [degrees(r["yaw_rate"]) for r in settled]
    world = [rate for _, rate in heading_rates(settled)]
    saturation = fmean(abs(r["yaw_command"]) >= .6-1e-8 for r in settled)
    yaw_reserve = degrees(.6)-percentile(list(map(abs, cmd)), .95)
    print(f"{name}: {terminal['status']} {terminal['time']:.3f} s; target {target:g} m/s; "
          f"active min speed {min(map(speed, active)):.4f}, settled span "
          f"{settled[-1]['state_time']-settled[0]['state_time']:.3f} s")
    print(f"  assessed {result}; speed RMS/p95/max {error}")
    print(f"  settled yaw command/body gyro z/derived ENU rate signed means "
          f"{fmean(cmd):.3f}/{fmean(body):.3f}/{fmean(world):.3f} deg/s; "
          f"p95 reserve {yaw_reserve:.3f} deg/s; limit fraction {saturation:.3%}; "
          f"full yaw limit fraction {fmean(abs(r['yaw_command'])>=.6-1e-8 for r in rows):.3%}")
    initial = rows[0]
    print(f"  initial yaw/target {degrees(initial['attitude'][2]):.3f}/{degrees(initial['heading_ref']):.3f} deg; "
          f"raw yaw wraps {sum(abs(b['attitude'][2]-a['attitude'][2])>3.14159 for a,b in zip(rows,rows[1:]))}; "
          f"heading-rate max {max(abs(r) for _,r in heading_rates(rows)):.3f} deg/s")
    if "body_angular_velocity" in settled[0]:
        gyro = [r["body_angular_velocity"] for r in settled]
        if any(r["body_angular_velocity"][2] != r["yaw_rate"] for r in settled):
            raise ValueError("native gyro z disagrees with driver yaw-rate input")
        print(f"  measured gyro x/y/z RMS/p95/max in deg/s "
              f"{[stats(degrees(value) for value in axis) for axis in zip(*gyro)]}")
    accel = [r for r in rows if r["phase"] == "accelerate"]
    brake = [r for r in rows if r["phase"] in ("braking", "hold")]
    startup = [r for r in rows if r["phase"] in ("takeoff", "acquire")]
    trajectory = [r for r in rows if r["phase"] in ("accelerate", "tracking", "braking", "hold")]
    lateral_accel = []
    longitudinal_accel = []
    for a, b in zip(settled, settled[20:]):
        ax, ay = ((v-u)/(20*meta["dt"]) for u, v in zip(a["velocity"][:2], b["velocity"][:2]))
        yaw = b["attitude"][2]
        longitudinal_accel.append(cos(yaw)*ax + sin(yaw)*ay)
        lateral_accel.append(-sin(yaw)*ax + cos(yaw)*ay)
    print(f"  GPS horizontal acceleration mean forward/left {fmean(longitudinal_accel):.3f}/"
          f"{fmean(lateral_accel):.3f} m/s²; startup heading RMS/p95/max {stats(map(heading_error,startup))}; "
          f"ramp heading {stats(map(heading_error,accel))}; brake heading {stats(map(heading_error,brake))}")
    print(f"  brake {brake[0]['state_time']:.3f}–{terminal['time']:.3f} s, "
          f"ground displacement {dist(brake[0]['position'][:2],brake[-1]['position'][:2]):.3f} m, "
          f"terminal speed {speed(brake[-1]):.4f} m/s; target drift "
          f"{max(abs(degrees(wrap(r['heading_ref']-brake[0]['heading_ref']))) for r in brake):.6f} deg")
    rates = list(kinematics(settled, meta["dt"]))
    reference = [r["reference_headroom"] for r in settled]
    reserve = (
        7-percentile([hypot(*d["pre_limit_enu"]) for d in reference], .95),
        1.3-percentile([r["demand"] for r in rates], .95),
        1.2-percentile([abs(d["cross_track_correction"]) for d in reference], .95),
        4.5-percentile(list(map(raw_accel, settled)), .95),
        25-percentile([tilt(r["authority"]["attitude_target"]) for r in settled], .95),
    )
    lap_times = [r["state_time"] for r in rows if "lap_completed" in r["events"]]
    joins = [r["state_time"] for r in active if "segment_entered" in r["events"]]
    if joins:
        transition = [r for r in active if any(abs(r["state_time"]-t)<=2 for t in joins)]
        print(f"  joins: min speed {min(map(speed,transition)):.4f} m/s, "
              f"heading RMS/p95/max {stats(map(heading_error,transition))}")
    print(f"  reserves reference/slew/correction/acceleration/tilt {tuple(round(v,4) for v in reserve)}; "
          f"lap times {lap_times}; peak motor API target "
          f"{max(abs(m) for r in trajectory if 'authority' in r for m in r['authority']['motors']):.3f} rad/s")
    needed = 2 if name in ("right", "left", "fixed", "right-realtime", "right-gyro", *COMPOSITE) else int(name in ("H0", "H1", "lower"))
    if name != "cancelled" and (terminal["status"] != "complete" or len(lap_times) != needed):
        raise ValueError(f"{name}: did not complete required route")
    if name == "cancelled" and terminal["status"] != "cancelled":
        raise ValueError("operator cancellation did not reach cancelled status")
    if name not in ("fixed", "cancelled"):
        cross = result["cross"]
        angle = result["beta"]
        checks = {
            "speed": abs(result["speed_mean"]-target) <= .25 and error[0] <= .5,
            "path": cross[0] <= (2 if name in COMPOSITE else 1 if name in ORBITS else .5)
                    and (name not in COMPOSITE or cross[2] <= 5),
            "altitude": result["altitude"][0] <= .5,
            "yaw": result["heading"][0] <= 3 and result["heading"][1] <= 5 and saturation < .01,
            "alignment": angle[0] <= 5 and angle[1] <= 10 and result["lateral"][0] <= .4
                         and result["forward_fraction"] >= .99,
            "reserve": all(r >= lower for r, lower in zip(reserve, (.08, .195, .15, .25, 1.5))),
            "guard": not any("overspeed_guard" in r["events"] for r in rows),
        }
        print(f"  acceptance {checks}")
    return active, assessed


def arrows(path, series):
    """Render actual positions, authored reference samples, and yaw arrows on common ENU axes."""
    points = [r["position"] for _, rows in series for r in rows[::150]]
    xs, ys = zip(*(p[:2] for p in points))
    cx, cy = (max(xs)+min(xs))/2, (max(ys)+min(ys))/2
    scale = min(540/max(1,max(xs)-min(xs)), 255/max(1,max(ys)-min(ys)))
    loc = lambda p: (320+(p[0]-cx)*scale, 170-(p[1]-cy)*scale)
    parts = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 640 340">',
             '<rect width="640" height="340" fill="white"/>',
             '<text x="20" y="23" font-family="sans-serif" font-size="16">Webots ENU motion and measured heading</text>']
    for index, (label, rows) in enumerate(series):
        color = ("#1672a2", "#bd482d")[index]
        actual = rows[::max(1,len(rows)//450)]
        if index == 0:
            geometry = " ".join("%.2f,%.2f" % loc(r["projection"]["sample"]["position"]) for r in actual)
            parts.append(f'<polyline points="{geometry}" fill="none" stroke="#6f767c" stroke-width="1.8" stroke-dasharray="4 3"/>')
        trajectory = " ".join("%.2f,%.2f" % loc(r["position"]) for r in actual)
        parts.append(f'<polyline points="{trajectory}" fill="none" stroke="{color}" stroke-width="1.1"/>')
        for row in rows[::max(1,len(rows)//13)]:
            x, y = loc(row["position"])
            angle = row["attitude"][2]
            delta = lambda length, az: (x+length*cos(az), y-length*sin(az))
            s = f"{x:.2f},{y:.2f}"
            tip = "%.2f,%.2f" % delta(19, angle)
            for wing in (-.34, .34):
                end = "%.2f,%.2f" % delta(13, angle+wing)
                parts.append(f'<polyline points="{s} {tip} {end}" fill="none" stroke="{color}" stroke-width="1.5"/>')
        parts.append(f'<text x="{18+170*index}" y="324" fill="{color}" font-family="sans-serif">{escape(label)}</text>')
    parts.append('<text x="360" y="324" font-family="sans-serif" fill="#555">Dashed: path • East → North ↑</text></svg>')
    path.write_text("\n".join(parts))


def chart(folder, name, rows, active):
    def reduced(group):
        return group[::max(1,len(group)//1100)] + group[-1:]

    full, moved = reduced(rows), reduced(active)
    s = lambda label, group, fn: (label, [(r["state_time"], fn(r)) for r in group])
    plot(folder / f"{name}-heading.svg", f"{name} · Webots simulation time (s)", [
        ("Heading and reference (wrapped deg)", [
            s("Measured", full, lambda r: degrees(r["attitude"][2])),
            s("Reference", full, lambda r: degrees(r["heading_ref"])),
        ], False),
        ("Wrapped heading error (deg)", [s("Error", full, heading_error)], False),
        ("Yaw rates (deg/s)", [
            s("Command", full, lambda r: degrees(r["yaw_command"])),
            s("Body gyro z", full, lambda r: degrees(r["yaw_rate"])),
            ("ENU derivative", list(heading_rates(rows))[::max(1, len(rows)//1100)]),
        ], False),
        ("Forward and lateral horizontal velocity (m/s)", [
            s("Forward", full, lambda r: forward_velocity(r)[0]),
            s("Lateral", full, lambda r: forward_velocity(r)[1]),
        ], False),
        ("Horizontal velocity angle (deg), speed ≥2 m/s", [
            s("Alignment", [r for r in moved if speed(r)>=2], beta),
        ], False),
        ("Roll and pitch (deg)", [
            s("Roll", full, lambda r: degrees(r["attitude"][0])),
            s("Pitch", full, lambda r: degrees(r["attitude"][1])),
        ], False),
        ("Actual speed (m/s) and cross-track error (m)", [
            s("Ground speed", full, speed),
            s("Cross-track", moved, lambda r: r["projection"]["cross_track"]),
        ], False),
        ("Altitude (m) and actual vertical correction (m/s command)", [
            s("Altitude error", full, lambda r: r["position"][2]-r["reference"]["position"][2]),
            s("Climb command", full, lambda r: r["climb_command"]),
        ], False),
    ])
    arrows(folder / f"{name}-path.svg", [(name, active)])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", type=Path)
    parser.add_argument("--fixed-logs", type=Path)
    parser.add_argument("--plots", type=Path)
    args = parser.parse_args()
    if args.plots:
        args.plots.mkdir(parents=True, exist_ok=True)
    right = None
    fixed = None
    for name in CASES:
        if not (args.logs/f"{name}.jsonl").exists():
            continue
        group = load_trace(args.logs, name)
        active, _ = report(name, group)
        if name == "right":
            right = group[1], active
        if name == "fixed":
            fixed = active
        if name in ("right-realtime", "right-gyro") and right:
            a, b = right[0], group[1]
            parity = len(a) == len(b) and all(l["events"] == r["events"] for l, r in zip(a, b))
            print(f"  repeat {len(a)}/{len(b)} ticks, events parity={parity}, peak ENU delta "
                  f"{max(dist(l['position'],r['position']) for l,r in zip(a,b)):.8f} m")
        if args.fixed_logs and name in BASELINES:
            _, prior, final = load_trace(args.fixed_logs, BASELINES[name])
            moving = [r for r in prior if r["phase"] == "tracking"]
            settled = [r for r in moving if r["state_time"]-moving[0]["state_time"] >= 15]
            print(f"  A4e fixed comparison duration {final['time']:.3f} s, minimum {min(map(speed,moving)):.4f}, "
                  f"{metrics(moving if name in COMPOSITE else settled)}")
        if args.plots and name in ("straight", "right", "left", "rectangle", "racetrack", "cancelled"):
            chart(args.plots, name, group[1], active)
    if args.plots and right and fixed:
        arrows(args.plots / "fixed-versus-tangent.svg", [("Tangent heading", right[1]), ("Fixed heading", fixed)])


if __name__ == "__main__":
    main()
