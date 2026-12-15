#!/usr/bin/env python3
"""Audit fixed-wing payload references from committed Webots JSONL poses."""

import argparse
from hashlib import file_digest
from itertools import pairwise, zip_longest
import json
from math import degrees, dist
from pathlib import Path

from characterize_mission_motion import observation_windows, rpy, statistics
from replay_slam_payload import _angular_speed, _intervals, _origin_motion, _tilt
from validate_mission_a4a import plot
from webot_package.mission_result_adapters import quaternion
from webot_package.slam_payload import (
    AircraftPose, FORWARD, IDENTITY, OPTICAL_FORWARD, MountConfig, PayloadConfig, Pose,
    SensorAssemblyConfig, initialize, rotate, rotation_distance, step,
)
from webot_package.slam_payload_webots import POSE_LIMIT, TIME_LIMIT, pose_error


def native(path):
    with path.open() as stream:
        yield from map(json.loads, stream)


def equal_aircraft(left, right):
    """Compare all records after removing only the new payload evidence."""
    count = 0
    for a, b in zip_longest(native(left), native(right)):
        if a is None or b is None:
            raise ValueError("unmatched aircraft records")
        for row in (a, b):
            row.pop("payload", None)
        if a != b:
            raise ValueError(f"aircraft record differs at record {count}")
        count += 1
    return count


def _resolved(record):
    data = record["configuration"]
    assembly = data["assembly"]
    mount = data["mount"]
    return PayloadConfig(data["id"], SensorAssemblyConfig(
        assembly["id"], *(Pose(**assembly[key]) for key in ("camera", "ahrs", "laser"))),
        MountConfig(**{**mount, "pivot": Pose(**mount["pivot"])}))


def _kinematic_rows(samples, name):
    return [{"simulation_time_s": time, "position_enu_m": poses[name].position_m,
             "orientation": {"quaternion_xyzw": poses[name].quaternion_xyzw}}
            for time, poses in samples]


def _finish(stats):
    return {name: {key: statistics(values) for key, values in axes.items()} for name, axes in stats.items()}


def validate(path):
    with path.open("rb") as stream:
        digest = file_digest(stream, "sha256").hexdigest()
    source = native(path)
    metadata = next(source)
    config = _resolved(metadata["payload"])
    outcomes, samples, actual_relative, expected_history = [], [], [], []
    errors = {}
    time_mismatches = travel_ticks = rate_ticks = missing = 0
    model_errors = []
    terminal = None
    state = None

    def collect(name, result):
        group = errors.setdefault(name, {})
        for key, value in result.items():
            group.setdefault(key, []).append(value)

    for row in source:
        if row["record"] == "mission_terminal":
            terminal = row
            continue
        tick = len(samples)
        if row.get("record") != "mission_tick" or row["tick"] != tick:
            raise ValueError(f"{path}: noncontiguous tick at {tick}")
        log = row.get("payload")
        if log is None:
            missing += 1
            raise ValueError(f"{path}: missing payload at {tick}")
        time = row["webots_time_s"]
        body = Pose(row["webots_position"], quaternion(row["webots_orientation"]))
        aircraft = AircraftPose(time, body)
        state = initialize(config, aircraft) if state is None else step(state, aircraft)
        expected = state.snapshot
        frames = {name: Pose(**log["actual"][name]) for name in ("pivot", "payload", "ahrs", "camera", "laser")}
        mount_relative = frames["pivot"].inverse().compose(frames["payload"])
        actual_relative.append(mount_relative.quaternion_xyzw)
        expected_history.append(expected.payload)
        samples.append((time, {"aircraft": body, **frames}))
        outcomes.extend(row["guidance"]["events"])
        time_error = max(abs(time - log["simulation_time_s"]), abs(time - tick * metadata["aircraft"]["step_s"]))
        time_mismatches += time_error > TIME_LIMIT or log["aircraft_tick"] != tick
        travel_ticks += log["travel_limited"]
        rate_ticks += log["rate_limited"]
        model_errors.append(log["target_error_rad"])
        for name, value in frames.items():
            collect(name, pose_error(value, getattr(expected, name)))
        collect("pivot_attachment", pose_error(body.inverse().compose(frames["pivot"]), config.mount.pivot))
        collect("relative_mount", pose_error(mount_relative, expected.pivot.inverse().compose(expected.payload)))
        collect("ahrs_to_camera", pose_error(frames["ahrs"].inverse().compose(frames["camera"]),
                                             config.assembly.ahrs.inverse().compose(config.assembly.camera)))
        collect("camera_to_laser", pose_error(frames["camera"].inverse().compose(frames["laser"]),
                                             config.assembly.camera.inverse().compose(config.assembly.laser)))
        laser = rotate(frames["laser"].quaternion_xyzw, FORWARD)
        collect("laser_beam", {"vector_norm": dist(laser, expected.beam_direction_enu),
                               "logged_vector_norm": dist(laser, log["beam_direction_enu"]),
                               "camera_axis_vector_norm": dist(laser, rotate(frames["camera"].quaternion_xyzw,
                                                                              OPTICAL_FORWARD))})

    if not samples or terminal is None or terminal["status"] != "complete":
        raise ValueError(f"{path}: flight did not complete")
    if terminal["last_valid_tick"] != len(samples)-1 or outcomes.count("mission_completed") != 1:
        raise ValueError(f"{path}: inconsistent terminal or mission completion count")
    residual_failure = any(max(values) > POSE_LIMIT for group in errors.values()
                           for key, values in group.items()
                           if key != "camera_axis_vector_norm" or config.assembly.range_initializer_compatible)
    if residual_failure or time_mismatches:
        raise ValueError(f"{path}: payload pose or time exceeds acceptance limits")
    if config.mount.mode == "rigid":
        nominal = config.mount.pivot.compose(Pose(config.mount.payload_offset_m))
        if any(max(pose_error(frames["aircraft"].inverse().compose(frames["payload"]), nominal).values())
               > POSE_LIMIT for _, frames in samples):
            raise ValueError(f"{path}: rigid mount changed relative to the aircraft")
    shifted = {}
    for shift in (-1, 0, 1):
        results = [pose_error(frames["payload"], expected_history[index+shift])
                   for index, (_, frames) in enumerate(samples) if 0 <= index+shift < len(samples)]
        shifted[str(shift)] = {key: statistics([r[key] for r in results]) for key in results[0]}
    if any(shifted["0"][key]["rms"] > shifted[str(shift)][key]["rms"] + POSE_LIMIT
           for shift in (-1, 1) for key in ("position_m", "rotation_rad")):
        raise ValueError(f"{path}: shifted replay improves agreement")
    travel = [degrees(rotation_distance(IDENTITY, q)) for q in actual_relative]
    rates = [degrees(rotation_distance(a, b))/(right[0]-left[0]) for (a, b), (left, right)
             in zip(pairwise(actual_relative), pairwise(samples))]
    if config.mount.mode == "approximate_stabilized" and (
            max(travel) > degrees(config.mount.max_relative_travel_rad)+1e-7
            or max(rates) > degrees(config.mount.max_relative_rate_rad_s)+1e-7):
        raise ValueError(f"{path}: actual mounting limits exceeded")
    frames = {name: _kinematic_rows(samples, name) for name in ("aircraft", "ahrs", "camera")}
    motion = {}
    for name, rows in frames.items():
        summary = {"relative_by_hz": _intervals([rows]), "angular_speed_deg_s": statistics(_angular_speed([rows]))}
        if name != "camera":
            euler = [rpy(r["orientation"]["quaternion_xyzw"]) for r in rows]
            summary.update({k: statistics([degrees(v[i]) for v in euler], circular=i == 2)
                            for i, k in enumerate(("roll_deg", "pitch_deg", "heading_deg"))})
            summary["tilt_deg"] = statistics([_tilt(r["orientation"]["quaternion_xyzw"]) for r in rows])
        if name != "aircraft":
            summary.update(_origin_motion([rows], [frames["aircraft"]]))
        motion[name] = summary
    return {"source_sha256": digest, "samples": len(samples), "last_time_s": samples[-1][0],
            "configuration": metadata["payload"], "terminal_status": terminal["status"],
            "pose_residuals": _finish(errors), "timestamp_mismatch_count": time_mismatches,
            "missing_or_invalid_samples": missing, "shifted_payload_comparison": shifted,
            "mount_travel_deg": statistics(travel), "mount_rate_deg_s": statistics(rates),
            "travel_limited_ticks": travel_ticks, "rate_limited_ticks": rate_ticks,
            "target_error_deg": statistics([degrees(v) for v in model_errors]), "motion": motion}, frames


def _plot(path, traces):
    panels = []
    for title, group in (("Calm rectangle", ("e1", "e2")), ("Disturbed straight", ("e3", "e4"))):
        for i, name in enumerate(("Roll", "Pitch")):
            panels.append((f"{title} · {name} (°)", [(tag, [
                (r["simulation_time_s"], degrees(rpy(r["orientation"]["quaternion_xyzw"])[i]))
                for r in traces[tag]["ahrs"][::16]]) for tag in group], False))
        panels.append((f"{title} · 30 Hz optical-reference rotation (°)", [
            (tag, [((i+1)/30, v["rotation_deg"]) for i,v in
                   enumerate(observation_windows(traces[tag]["camera"], 30)) if i % 4 == 0])
            for tag in group], False))
    plot(path, "Actual Webots payload-reference motion (time in seconds)", panels)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("campaign", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--calm-baseline", type=Path, required=True)
    parser.add_argument("--disturbed-baseline", type=Path, required=True)
    args = parser.parse_args()
    paths = {f"e{i}": args.campaign/f"e{i}.jsonl" for i in range(5)}
    with paths["e0"].open("rb") as fresh, args.calm_baseline.open("rb") as prior:
        if any(a != b for a, b in zip_longest(fresh, prior)):
            raise ValueError("disabled trace is not byte-identical to the archived baseline")
    parity = {tag: equal_aircraft(paths[left], right) for tag, left, right in (
        ("calm_rigid", "e1", paths["e0"]), ("calm_ideal", "e2", paths["e0"]),
        ("disturbed_rigid", "e3", args.disturbed_baseline), ("disturbed_approximate", "e4", paths["e3"]))}
    results, traces = {}, {}
    for tag in ("e1", "e2", "e3", "e4"):
        results[tag], traces[tag] = validate(paths[tag])
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output/"pose-validation.json").write_text(json.dumps(
        {"disabled_byte_identical": True, "exact_aircraft_records": parity, "results": results},
        indent=2, allow_nan=False)+"\n")
    _plot(args.output/"payload-motion.svg", traces)


if __name__ == "__main__":
    main()
