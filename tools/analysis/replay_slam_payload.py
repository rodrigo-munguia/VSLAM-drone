#!/usr/bin/env python3
"""Replay FW-A4b mounts over normalized aircraft states and measure derived motion."""

import argparse
from dataclasses import asdict
from hashlib import file_digest
from itertools import pairwise
import json
from math import atan2, degrees, dist, hypot, isfinite
from pathlib import Path

from characterize_mission_motion import continuous, observation_windows, read, rpy, statistics
from validate_mission_a4a import plot
from webot_package.slam_payload import AircraftPose, Pose, initialize, observe, rotate, rotation_distance, step
from webot_package.slam_payload_config import load_payload

DEFAULTS = ("slam-rigid", "slam-ideal-stabilized", "slam-stabilized")


def _digest(path):
    with path.open("rb") as stream:
        return file_digest(stream, "sha256").hexdigest()


def _rows(snapshots, frame):
    rows = []
    for s in snapshots:
        pose = s.aircraft.pose if frame == "aircraft" else getattr(s, frame)
        rows.append({"simulation_time_s": s.aircraft.time_s, "position_enu_m": pose.position_m,
                     "orientation": {"quaternion_xyzw": pose.quaternion_xyzw}})
    return rows


def _intervals(spans):
    output = {}
    for hz in (15, 30, 60):
        increments = [item for span in spans for item in observation_windows(span, hz)]
        output[str(hz)] = {key: statistics([item[key] for item in increments])
                           for key in ("translation_m", "vertical_absolute_m", "rotation_deg")}
    return output


def _angular_speed(spans):
    return [degrees(rotation_distance(a["orientation"]["quaternion_xyzw"], b["orientation"]["quaternion_xyzw"])) /
            (b["simulation_time_s"] - a["simulation_time_s"])
            for span in spans for a, b in pairwise(span)]


def _tilt(q):
    x, y, z = rotate(q, (0, 0, 1))
    return degrees(atan2(hypot(x, y), z))


def _origin_motion(spans, aircraft_spans):
    lever_changes, absolute_steps, offsets = [], [], []
    for rows, aircraft in zip(spans, aircraft_spans):
        positions = [r["position_enu_m"] for r in rows]
        levers = [tuple(a-b for a,b in zip(p, r["position_enu_m"])) for p,r in zip(positions, aircraft)]
        offsets.extend(hypot(*v) for v in levers)
        lever_changes.extend(dist(a,b) for a,b in pairwise(levers))
        absolute_steps.extend(dist(a,b) for a,b in pairwise(positions))
    return {"distance_travelled_m": sum(absolute_steps), "offset_from_aircraft_m": statistics(offsets),
            "lever_arm_increment_m": statistics(lever_changes)}


def _simulate(config, runs):
    camera_expected = config.assembly.ahrs.inverse().compose(config.assembly.camera)
    laser_expected = config.assembly.camera.inverse().compose(config.assembly.laser)
    series = []
    for run in runs:
        samples = [AircraftPose(row["simulation_time_s"], Pose(row["position_enu_m"],
                   row["orientation"]["quaternion_xyzw"])) for row in run]
        state = initialize(config, samples[0])
        snapshots = [observe(state)]
        for sample in samples[1:]:
            state = step(state, sample)
            snapshots.append(observe(state))
        series.append(snapshots)
    all_samples = [s for run in series for s in run]
    errors_m, errors_rad = [], []
    for s in all_samples:
        for expected, relative in ((camera_expected, s.ahrs.inverse().compose(s.camera)),
                                   (laser_expected, s.camera.inverse().compose(s.laser))):
            errors_m.append(dist(relative.position_m, expected.position_m))
            errors_rad.append(rotation_distance(relative.quaternion_xyzw, expected.quaternion_xyzw))
    frames = {frame: [_rows(run, frame) for run in series] for frame in ("aircraft", "ahrs", "camera")}
    metrics = {"config": asdict(config), "samples": len(all_samples),
               "range_initializer_geometry_compatible": config.assembly.range_initializer_compatible,
               "mount_travel_deg": statistics([degrees(s.relative_travel_rad) for s in all_samples]),
               "mount_rate_deg_s": statistics([degrees(s.relative_rate_rad_s) for s in all_samples
                                              if s.relative_rate_rad_s is not None]),
               "tilt_deg": statistics([_tilt(s.ahrs.quaternion_xyzw) for s in all_samples]),
               "orientation_target_error_deg": statistics([degrees(s.target_error_rad) for s in all_samples]),
               "travel_limited_samples": sum(s.travel_limited for s in all_samples),
               "rate_limited_samples": sum(s.rate_limited for s in all_samples),
               "held_heading_samples": sum(s.heading_projection_unavailable for s in all_samples),
               "internal_translation_error_max_m": max(errors_m),
               "internal_rotation_error_max_rad": max(errors_rad)}
    for name, spans in frames.items():
        entry = {"angular_speed_deg_s": statistics(_angular_speed(spans)), "relative_by_hz": _intervals(spans)}
        if name != "camera":
            euler = [rpy(r["orientation"]["quaternion_xyzw"]) for rows in spans for r in rows]
            for axis,key in enumerate(("roll_deg", "pitch_deg", "heading_deg")):
                entry[key] = statistics([degrees(x[axis]) for x in euler], circular=axis == 2)
        if name != "aircraft":
            entry.update(_origin_motion(spans, frames["aircraft"]))
        metrics[name] = entry
    return metrics, series


def _figure(path, title, series):
    display = {"slam-rigid": "rigid", "slam-ideal-stabilized": "ideal",
               "slam-stabilized": "approximate", "slam-stabilized-fixed-heading": "fixed heading"}
    series = {display.get(name, name): spans for name, spans in series.items()}
    # Per-span series deliberately leave gaps rather than interpolating across them.
    def traces(get, aircraft=False):
        result = []
        watched = {"aircraft": next(iter(series.values()))} if aircraft else series
        for name, spans in watched.items():
            for index, run in enumerate(spans):
                sampled = run[::10] if (len(run)-1) % 10 == 0 else [*run[::10], run[-1]]
                points = [(s.aircraft.time_s, get(s)) for s in sampled]
                result.append((name if index == 0 else f"{name} span {index+1}", points))
        return result

    def orientation(axis, aircraft=False):
        return traces(lambda s: degrees(rpy(s.aircraft.pose.quaternion_xyzw if aircraft
                                           else s.ahrs.quaternion_xyzw)[axis]), aircraft)
    relative = []
    origins = []
    for name, spans in series.items():
        for index, run in enumerate(spans):
            label = name if index == 0 else f"{name} span {index+1}"
            camera = _rows(run, "camera")
            start = run[0].aircraft.time_s
            increments = list(observation_windows(camera, 30))
            stride = max(1, len(increments)//700)
            relative.append((label, [(start+(i+1)/30, increments[i]["rotation_deg"])
                                     for i in range(0, len(increments), stride)]))
            origins.extend([
                (f"{label} AHRS", [(s.aircraft.time_s, s.ahrs.position_m[2] - s.aircraft.pose.position_m[2])
                                    for s in run[::10]]),
                (f"{label} camera", [(s.aircraft.time_s, s.camera.position_m[2] - s.aircraft.pose.position_m[2])
                                     for s in run[::10]]),
            ])
    panels = [(label, orientation(axis, True)+orientation(axis), False)
              for axis,label in enumerate(("Roll (°)", "Pitch (°)", "Heading (° ENU)"))]
    panels.extend([
        ("Payload tilt from level (°)", traces(lambda s: _tilt(s.ahrs.quaternion_xyzw)), False),
        ("Relative mounting travel (°)", traces(lambda s: degrees(s.relative_travel_rad)), False),
        ("Relative mounting rate (°/s)", traces(lambda s: degrees(s.relative_rate_rad_s or 0)), False),
        ("30 Hz camera rotation (°)", relative, False),
        ("Sensor-origin height relative to aircraft (m)", origins, False),
    ])
    grouped = []
    for label, traces, equal in panels:
        visible = [(name, points) for name, points in traces if points]
        grouped.extend((label, visible[i:i+3], equal) for i in range(0, len(visible), 3))
    plot(path, title, grouped)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--states", required=True, type=Path)
    parser.add_argument("--payload", action="append", help="repeat to compare named or custom mounts")
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--plot", type=Path)
    parser.add_argument("--label", default="Historical aircraft trajectory")
    parser.add_argument("--step-s", type=float, default=.008)
    args = parser.parse_args()
    if not isfinite(args.step_s) or args.step_s <= 0:
        parser.error("step size must be finite and positive")
    if args.plot and (args.plot.exists() or args.plot.resolve() == args.output.resolve()):
        parser.error("plot output must be a distinct new file")
    digest = _digest(args.states)
    rows = list(read(args.states))
    runs = list(continuous(rows, args.step_s*1.5))
    if not any(len(run) > 1 for run in runs):
        parser.error("at least one pair of continuous aircraft samples is required")
    results, series = {}, {}
    for value in (args.payload or DEFAULTS):
        config = load_payload(value)
        if config.id in results:
            parser.error(f"duplicate payload id {config.id}")
        results[config.id], series[config.id] = _simulate(config, runs)
    if _digest(args.states) != digest:
        raise RuntimeError("aircraft source changed during replay")
    with args.output.open("x") as stream:
        json.dump({"label": args.label, "input_sha256": digest, "input_samples": len(rows),
                   "span_lengths": [len(run) for run in runs], "nominal_step_s": args.step_s,
                   "mounts": results}, stream, indent=2, allow_nan=False)
        stream.write("\n")
    if args.plot:
        _figure(args.plot, args.label, series)


if __name__ == "__main__":
    main()
