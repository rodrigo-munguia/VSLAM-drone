#!/usr/bin/env python3
"""Validate physical multirotor committed payload sidecars."""

import argparse
from collections import Counter
from itertools import zip_longest
import json
from math import atan2, degrees, dist, fsum, hypot
from pathlib import Path
from struct import unpack

from characterize_mission_motion import observation_windows, relative, rotation_vector, rpy, statistics
from validate_mission_a4a import plot
from webot_package.slam_payload import rotate, rotation_distance


def records(path):
    with path.open() as stream:
        yield from map(json.loads, stream)


def parity(base, active):
    maximum = {}

    def compare(a, b, field):
        if a == b:
            return
        if isinstance(a, dict) and isinstance(b, dict) and a.keys() == b.keys():
            for name in a:
                compare(a[name], b[name], f"{field}.{name}")
        elif isinstance(a, list) and isinstance(b, list) and len(a) == len(b):
            for left, right in zip(a, b):
                compare(left, right, f"{field}[]")
        elif type(a) is float and type(b) is float:
            maximum[field] = max(maximum.get(field, 0), abs(a-b))
        else:
            raise AssertionError((field, a, b))

    for a, b in zip_longest(
        (r for r in records(base) if r["record"] != "metadata"),
        (r for r in records(active) if r["record"] != "metadata"),
    ):
        compare(a, b, "record")
    tolerance = 1e-6
    assert max(maximum.values(), default=0) < tolerance, maximum
    return {"exact": not maximum, "absolute_tolerance": tolerance, "max_delta_by_field": maximum}


def summarize(path):
    metadata, *rows, terminal = records(path)
    assert terminal["status"] == "complete", terminal
    if "payload" not in metadata:
        return {"terminal": terminal, "aircraft_records": len(rows)}, {}
    refs = list(records(Path(metadata["payload"]["trace"])))
    count, validity = Counter(), Counter()
    phases = Counter(row.get("phase") for row in rows if row.get("phase"))
    native_carrier_error = []
    actual_mount_quaternions = []
    reference_series = {"camera": [], "ahrs": [], "payload": []}
    angle, body_angle, travel, rate, closure, ahrs, pose, ranges = ([] for _ in range(8))
    probes = {"gyro": [], "accel": []}
    decomposition = {"gyro": [], "accel": []}
    references = {"gyro": [], "accel": []}
    lever, gravity, translation, tilt, held_delta, prior_target_error = ([] for _ in range(6))
    prior_target = None
    series = {name: [] for name in ("body_roll", "payload_roll", "laser", "lag")}
    seed = metadata["sensors"]["imu"]["seed"]
    image_directory = Path(metadata["sensors"]["image_directory"])
    for i,r in enumerate(refs):
        assert r["tick"] == i and r["input_body_tick"] == (i-1 if i else None)
        payload = r["payload"]
        assert abs(payload["simulation_time_s"]-i*.008) < 1e-8
        pose.extend(max(v.values()) for v in payload["pose_errors"].values())
        actual_mount_quaternions.append(payload["actual_relative_quaternion_xyzw"])
        for key, values in reference_series.items():
            frame = payload["actual"][key]
            values.append({"simulation_time_s": r["webots_time_s"], "position_enu_m": frame["position_m"],
                           "orientation": {"quaternion_xyzw": frame["quaternion_xyzw"]}})
        q_payload = payload["actual"]["payload"]["quaternion_xyzw"]
        up = rotate(q_payload, (0,0,1))
        tilt.append(degrees(atan2(hypot(*up[:2]),up[2])))
        target = relative(payload["actual"]["pivot"]["quaternion_xyzw"], payload["desired_quaternion_xyzw"])
        if prior_target is not None:
            held_delta.append(degrees(rotation_distance(prior_target,target)))
            prior_target_error.append(degrees(rotation_distance(
                payload["actual_relative_quaternion_xyzw"],prior_target)))
        prior_target = target
        travel.append(degrees(payload["relative_travel_rad"]))
        if payload["relative_rate_rad_s"] is not None:
            rate.append(degrees(payload["relative_rate_rad_s"]))
        angle.append([degrees(x) for x in rpy(payload["actual"]["ahrs"]["quaternion_xyzw"])])
        if "flight_ahrs_xyzw" in r:
            body_angle.append([degrees(x) for x in rpy(r["flight_ahrs_xyzw"])])
            series["body_roll"].append((i*.008,body_angle[-1][0]))
            series["payload_roll"].append((i*.008,angle[-1][0]))
            series["lag"].append((i*.008,degrees(payload["target_error_rad"])))
        for name,sample in r.get("sensors",{}).items():
            period = metadata["sensors"]["effective_sampling_period_ms"][name]//8
            assert sample["sequence"] == count[name]
            count[name] += 1
            assert sample["pose_tick"] == count[name]*period and i-sample["pose_tick"] == int(name=="imu")
            if name == "camera":
                with (image_directory/sample["file"]).open("rb") as image:
                    header = image.read(24)
                assert header[:8] == b"\x89PNG\r\n\x1a\n"
                assert unpack(">II",header[16:24]) == (sample["width"],sample["height"])
            elif name == "ahrs":
                assert sample["valid"]
                ahrs.append(rotation_distance(sample["quaternion_xyzw"],payload["actual"]["ahrs"]["quaternion_xyzw"]))
            elif name == "laser":
                validity[sample["status"]] += 1
                if sample["valid"]:
                    ranges.append(sample["range_m"])
                    series["laser"].append((i*.008,sample["range_m"]))
            elif name == "imu":
                diagnostic = r["imu_truth"]
                assert sample["seed"] == seed
                stencil = refs[i-2:i+1]
                frames = [point["payload"]["actual"]["ahrs"] for point in stencil]
                q0,qc,q1 = [frame["quaternion_xyzw"] for frame in frames]
                x,y,z,w = qc
                angular = rotate(relative(qc,q0), [v/.016 for v in rotation_vector(relative(q0,q1))])
                def acceleration(positions):
                    return tuple(fsum((a,c,-2*b))/.008**2 for a,b,c in zip(*positions))
                area = acceleration([frame["position_m"] for frame in frames])
                carrier_accel = acceleration([point["webots_position"] for point in stencil])
                lever.append(dist(area,carrier_accel))
                translation.append(hypot(*carrier_accel))
                gravity.append(rotate((-x,-y,-z,w),(0,0,metadata["sensors"]["gravity_mps2"])))
                specific = rotate((-x,-y,-z,w),(*area[:2],area[2]+metadata["sensors"]["gravity_mps2"]))
                references["gyro"].append(tuple(a-b for a,b in zip(angular,diagnostic["gyro"]["ideal"])))
                references["accel"].append(tuple(a-b for a,b in zip(specific,diagnostic["accel"]["ideal"])))
                prior = refs[i-1]["native_imu_probe"]
                for key,field in (("gyro","gyro_rad_s"),("accel","specific_force_mps2")):
                    d = diagnostic[key]
                    closure.append(dist(sample[field],tuple(a+b+c for a,b,c in zip(d["ideal"],d["bias"],d["white"]))))
                    if all(x is not None for x in prior[key]):
                        probes[key].append(dist(prior[key],d["ideal"]))
                        if key == "gyro":
                            previous = refs[i-1]
                            x,y,z,w = previous["payload"]["actual"]["ahrs"]["quaternion_xyzw"]
                            carrier = rotate((-x,-y,-z,w), previous["aircraft_velocity"][3:])
                            native_carrier_error.append(dist(prior[key],carrier))
                    decomposition[key].append(d)
    assert max(pose) < 1e-5 and max(ahrs) < 1e-5 and max(closure) < 1e-12
    actual_slew = 0.0
    if metadata["payload"]["configuration"]["mount"]["mode"] == "approximate_stabilized":
        actual_slew = max(degrees(rotation_distance(a,b))/.008
                          for a,b in zip(actual_mount_quaternions,actual_mount_quaternions[1:]))
        assert max(travel) <= 35+1e-7 and max(rate) <= 90+1e-7 and actual_slew <= 90+1e-6
    relative_pose = {}
    for key, sequence in reference_series.items():
        pairs = list(observation_windows(sequence,30))
        relative_pose[key] = {field:statistics([p[field] for p in pairs])
                              for field in ("rotation_deg","translation_m")}
    assert abs(refs[-1]["webots_time_s"]-terminal["time"]) <= .0080001
    return {
        "terminal": terminal, "configuration": metadata["payload"], "counts": dict(count), "pose_ticks": len(refs),
        "sensor_configuration":metadata["sensors"], "laser_validity": dict(validity),
        "laser_m": statistics(ranges), "ahrs_error_rad": max(ahrs), "pose_error_max": max(pose),
        "payload_rpy_std_deg": [statistics(v,circular=i==2)["std"] for i,v in enumerate(zip(*angle))],
        "body_rpy_std_deg": [statistics(v,circular=i==2)["std"] for i,v in enumerate(zip(*body_angle))],
        "payload_tilt_deg":statistics(tilt),
        "one_tick_target_change_deg":statistics(held_delta),
        "previous_input_target_error_deg":statistics(prior_target_error),
        "actual_mount_slew_max_deg_s":actual_slew,
        "carrier_translational_acceleration_mps2":statistics(translation),
        "gravity_projection_rms_axes_mps2":[statistics(axis)["rms"] for axis in zip(*gravity)],
        "travel_max_deg": max(travel), "rate_max_deg_s": max(rate),
        "target_error_deg": statistics([v for _,v in series["lag"]]),
        "initial_bias": refs[0]["imu_initial_bias"], "imu_closure_max": max(closure),
        "native_probe_center_tick_error": {k: statistics(v) for k,v in probes.items()},
        "inertial": {k: {"ideal_norm": statistics([hypot(*x["ideal"]) for x in v]),
                        "last_bias": v[-1]["bias"],
                        "white_rms": [statistics(axis)["rms"] for axis in zip(*(x["white"] for x in v))]}
                     for k,v in decomposition.items()},
        "travel_limit_ticks":sum(r["payload"]["travel_limited"] for r in refs),
        "rate_limit_ticks":sum(r["payload"]["rate_limited"] for r in refs),
        "lever_acceleration_difference_mps2":statistics(lever),
        "ideal_reference_rms_axes":{key:[statistics(axis)["rms"] for axis in zip(*values)]
                                     for key,values in references.items()},
        "aircraft_records":len(rows), "phases":dict(phases), "relative_pose_30_hz":relative_pose,
        "native_gyro_carrier_projection_error":statistics(native_carrier_error),
    },series


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("campaign",type=Path)
    parser.add_argument("output",type=Path)
    args = parser.parse_args()
    result, traces = {}, {}
    for tag in ("e0", "e1", "e2", "e3"):
        result[tag],traces[tag] = summarize(args.campaign/f"{tag}.jsonl")
    matches = {tag: parity(args.campaign/"e0.jsonl",args.campaign/f"{tag}.jsonl") for tag in ("e1","e2")}
    args.output.mkdir(parents=True,exist_ok=True)
    (args.output/"validation.json").write_text(json.dumps(
        {"aircraft_parity":matches,"runs":result},indent=2,allow_nan=False)+"\n")
    plot(args.output/"payload-motion.svg","Physical Mavic · committed payload observations",[
        ("E2 roll (deg)",[(k, traces["e2"][k][::16]) for k in ("body_roll","payload_roll")],False),
        ("E1 / E2 laser (m)",[(k,traces[k]["laser"][::5]) for k in ("e1","e2")],False),
        ("E3 heading-following target error (deg)",[("target residual",traces["e3"]["lag"][::16])],False),
    ])


if __name__ == "__main__":
    main()
