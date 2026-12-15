#!/usr/bin/env python3
"""Validate native sensor recordings against fixture geometry and committed poses."""

import argparse
from collections import Counter
from hashlib import sha256
from itertools import zip_longest
import json
from math import cos, degrees, dist, fsum, hypot, isfinite, sin, tan
from pathlib import Path
from statistics import fmean
from struct import unpack

from characterize_mission_motion import observation_windows, relative, rotation_vector, rpy, statistics
from validate_mission_a4a import plot
from webot_package.slam_payload import rotate, rotation_distance

SENSOR_FIELDS = ("sensors", "imu_truth", "imu_initial_bias")


def records(path):
    with path.open() as stream:
        yield from map(json.loads, stream)


def parity(path, baseline, *, mounts=False):
    for left, right in zip_longest(records(path), records(baseline)):
        assert left is not None and right is not None
        for row in (left,right):
            for key in SENSOR_FIELDS + (("payload",) if mounts else ()):
                row.pop(key, None)
        assert left == right, (path, baseline, left.get("tick"))


def short_replay(directory):
    data = [list(records(directory/f"{name}.jsonl"))[1:-1]
            for name in ("e1", "default", "explicit")]
    parity(directory/"e1.jsonl", directory/"default.jsonl")
    parity(directory/"default.jsonl", directory/"explicit.jsonl")
    count = 0
    for ideal, default, explicit in zip(*data, strict=True):
        assert default.get("imu_initial_bias") == explicit.get("imu_initial_bias")
        for key in ("ahrs", "imu"):
            left = default.get("sensors", {}).get(key)
            right = explicit.get("sensors", {}).get(key)
            assert left == right
            if key == "ahrs":
                assert left == ideal.get("sensors", {}).get(key)
        a, b, c = (r.get("imu_truth") for r in (ideal, default, explicit))
        assert b == c
        if b:
            count += 1
            for name in ("gyro", "accel"):
                assert a[name]["ideal"] == b[name]["ideal"]
                assert a[name]["bias"] == a[name]["white"] == [0,0,0]
    assert count > 0
    return {"equal_nominal_pairs": count, "identical_ideal_and_ahrs_with_camera_off": True}


def fixture(path):
    rows = {r["tick"]:r for r in records(path)}
    q_error = max(rotation_distance(r["ahrs"], r["pose"]["quaternion_xyzw"]) for r in rows.values())
    slant = []
    for i,r in rows.items():
        if "laser" in r and i < 300:
            beam = rotate(r["laser_pose"]["quaternion_xyzw"], (1,0,0))
            expected = -r["laser_pose"]["position_m"][2]/beam[2]
            slant.append(abs(expected-r["laser"]))
    gyro = max(dist(rows[t]["centered"]["gyro"], target) for t,target in (
        (10,(0,0,0)), (120,(.6,0,0)), (175,(0,.6,0)), (220,(0,0,.6)), (440,(0,0,.6))))
    accel = max(dist(rows[t]["centered"]["accel"], target) for t,target in (
        (10,(0,0,9.81)), (70,(2,0,9.81)), (365,(0,0,9.81)),
        (390,(0,0,0)), (415,(0,9.81*sin(.4),9.81*cos(.4))),
        (120,(0,9.81*sin(.6*(.952-.8)),9.81*cos(.6*(.952-.8))+.58*.6**2))))
    assert q_error < 1e-5 and max(slant) < .001 and gyro < 1e-6 and accel < 1e-5
    # Independent known-point projection, checked on both static and moving ticks.
    projection_errors = []
    for r in rows.values():
        if "camera_centroids_rgb" not in r:
            continue
        q = r["camera_pose"]["quaternion_xyzw"]
        origin = r["camera_pose"]["position_m"]
        for point, centroid in zip(((-2,-2,.045),(-2,2,.045),(2,-2,.045)),r["camera_centroids_rgb"]):
            x,y,z = rotate((-q[0],-q[1],-q[2],q[3]), tuple(a-b for a,b in zip(point,origin)))
            focal = 200/tan(1.57/2)
            assert len(centroid) == 2, "known optical target missing from image"
            projection_errors.append(dist((199.5+focal*x/z,119.5+focal*y/z),centroid))
    assert len(projection_errors) == 12 and max(projection_errors) < 2
    assert rows[315]["laser"] == 150 and rows[340]["laser"] < .1
    assert rows[120]["native_gyro"] == [0,0,0]
    assert all(not isfinite(x) for x in rows[70]["native_accel"])
    return {"ticks": len(rows), "ahrs_max_rad": q_error, "laser_max_slant_error_m": max(slant),
            "laser_level_m": rows[10]["laser"], "laser_oblique_m": rows[175]["laser"],
            "laser_far_native_m": rows[315]["laser"], "laser_near_native_m": rows[340]["laser"],
            "native_gyro_at_roll_rad_s": rows[120]["native_gyro"], "native_accel_finite": False,
            "ideal_gyro_analytic_max_rad_s": gyro,"ideal_accel_analytic_max_mps2": accel,
            "nested_gyro_rad_s": rows[275]["centered"]["gyro"],
            "camera_max_centroid_error_px": max(projection_errors), "camera_checked_targets": len(projection_errors)}


def flight(path):
    stream = records(path)
    metadata = next(stream)["sensors"]
    rows = list(stream)
    terminal = rows.pop()
    assert terminal["status"] == "complete"
    truth = [row["imu_truth"] for row in rows if "imu_truth" in row]
    counts, validity = Counter(), Counter()
    ahrs, ranges, closure, plots = [], [], [], []
    references = {"gyro": [], "accel": []}
    images = Path(metadata["image_directory"]) if "image_directory" in metadata else None
    for i,row in enumerate(rows):
        assert row["tick"] == i
        for name,s in row.get("sensors",{}).items():
            period = metadata["effective_sampling_period_ms"][name]//8
            counts[name] += 1
            assert s["sequence"] == counts[name]-1 and s["pose_tick"] == period*counts[name]
            assert abs(s["measurement_time_s"] - rows[s["pose_tick"]]["webots_time_s"]) < 1e-8
            assert abs(s["available_time_s"] - row["webots_time_s"]) < 1e-8
            assert i-s["pose_tick"] == int(name=="imu")
            if name=="camera":
                header = (images/s["file"]).read_bytes()[:24]
                assert header[:8] == b"\x89PNG\r\n\x1a\n"
                assert unpack(">II",header[16:24]) == (s["width"],s["height"])
            elif name=="ahrs":
                q = row["payload"]["actual"]["ahrs"]["quaternion_xyzw"]
                ahrs.append(rotation_distance(q,s["quaternion_xyzw"]))
            elif name=="laser":
                validity[s["status"]] += 1
                if s["valid"]:
                    ranges.append(s["range_m"])
            else:
                diag = row["imu_truth"]
                p0,pc,p1 = [r["payload"]["actual"]["ahrs"] for r in rows[i-2:i+1]]
                q0,qc,q1 = [p["quaternion_xyzw"] for p in (p0,pc,p1)]
                angular = rotate(relative(qc,q0), [x/.016 for x in rotation_vector(relative(q0,q1))])
                accel = [fsum((p0["position_m"][a],p1["position_m"][a],-2*pc["position_m"][a]))/.008**2
                         + (metadata["gravity_mps2"] if a==2 else 0) for a in range(3)]
                force = rotate((-qc[0],-qc[1],-qc[2],qc[3]),accel)
                for key,field,reference in (("gyro","gyro_rad_s",angular),("accel","specific_force_mps2",force)):
                    component = diag[key]
                    references[key].append([a-b for a,b in zip(reference,component["ideal"])])
                    closure.append(dist(s[field], [fsum(values) for values in zip(
                        component["ideal"],component["bias"],component["white"])]))
                plots.append((s["measurement_time_s"], hypot(*s["gyro_rad_s"]),hypot(*diag["gyro"]["ideal"]),
                              hypot(*s["specific_force_mps2"]),hypot(*diag["accel"]["ideal"]),
                              hypot(*diag["gyro"]["bias"]),hypot(*diag["accel"]["bias"])))
    assert max(ahrs,default=0) < 1e-5 and max(closure,default=0) < 1e-12
    for name,period in metadata["effective_sampling_period_ms"].items():
        assert counts[name] == (terminal["last_valid_tick"]-int(name=="imu"))//(period//8)
    state_metrics = {}
    for key in ("ahrs", "camera"):
        poses = [{"simulation_time_s": row["webots_time_s"],"position_enu_m": p["position_m"],
                  "orientation":{"quaternion_xyzw": p["quaternion_xyzw"]}}
                 for row in rows if (p:=row["payload"]["actual"][key])]
        steps = list(observation_windows(poses,30))
        state_metrics[key] = {"p95_pose_30hz": {k:statistics([x[k] for x in steps])["p95_abs"]
                                               for k in ("translation_m","rotation_deg")},
                              "rpy_spread_deg": [statistics([degrees(rpy(p["orientation"]["quaternion_xyzw"])[i])
                                                             for p in poses], circular=i==2)["std"] for i in range(3)]}
    inertial = {}
    for name in ("gyro", "accel"):
        values = [r[name] for r in truth]
        sensors = [row["sensors"]["imu"]["gyro_rad_s" if name=="gyro" else "specific_force_mps2"]
                   for row in rows if "imu" in row.get("sensors",{})]
        inertial[name] = {
            "ideal_magnitude":statistics([hypot(*x["ideal"]) for x in values]),
            "measured_magnitude":statistics([hypot(*x) for x in sensors]),
            "reference_rms_axes":[statistics(v)["rms"] for v in zip(*references[name])],
            "reference_max":max(hypot(*v) for v in references[name]),
            "white_rms_axes":[statistics(v)["rms"] for v in zip(*(r["white"] for r in values))],
            "total_error_rms_axes":[statistics(v)["rms"] for v in zip(*(
                tuple(b+w for b,w in zip(r["bias"], r["white"])) for r in values))],
            "walk_increment_rms_axes":[statistics(v)["rms"] for v in zip(*(
                tuple(b-a for a,b in zip(left["bias"],right["bias"])) for left,right in zip(values,values[1:])))],
            "last_bias":values[-1]["bias"]}
    digest = sha256()
    for entry in truth:
        digest.update(json.dumps({name:[entry[name]["bias"],entry[name]["white"]] for name in ("gyro","accel")},
                                 separators=(",",":")).encode())
    return {"samples": dict(counts), "sensor_configuration": metadata, "last_tick":terminal["last_valid_tick"],
            "ranges":statistics(ranges),"laser_status":dict(validity),"ahrs_max_rad":max(ahrs,default=0),
            "max_measurement_decomposition_error":max(closure,default=0),"motion":state_metrics,
            "imu_initial_bias":rows[0]["imu_initial_bias"],"inertial":inertial,"imu_errors_sha256":digest.hexdigest()}, plots


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("campaign",type=Path)
    parser.add_argument("output",type=Path)
    parser.add_argument("--a4c",type=Path,default=Path("/tmp/fw-a4c"))
    args = parser.parse_args()
    d = args.campaign
    parity(d/"e2.jsonl",args.a4c/"e3.jsonl")
    parity(d/"e3.jsonl",args.a4c/"e4.jsonl")
    parity(d/"e2.jsonl",d/"e3.jsonl",mounts=True)
    results, series = {}, {}
    for name in ("e1","e2","e3"):
        results[name],series[name]=flight(d/f"{name}.jsonl")
    assert results["e2"]["imu_errors_sha256"] == results["e3"]["imu_errors_sha256"]
    args.output.mkdir(parents=True,exist_ok=True)
    (args.output/"sensor-validation.json").write_text(json.dumps(
        {"fixture":fixture(d/"probe/fixture.jsonl"),"flights":results,"short_replay":short_replay(d),
         "exact_aircraft_payload_parity":True},
        indent=2,allow_nan=False)+"\n")
    plot(args.output/"inertial-motion.svg","Disturbed Webots flight · pose-derived raw IMU with nominal errors",[
        (f"{name} {title}",[(kind,[(r[0],r[column]) for r in series[name][::8]]) for kind,column in fields],False)
        for name in ("e2","e3") for title,fields in (
            ("angular speed (rad/s)",(("corrupted",1),("ideal",2))),
            ("specific-force norm (m/s²)",(("corrupted",3),("ideal",4))),
            ("gyro bias norm (rad/s)",(("bias",5),)),
            ("accel bias norm (m/s²)",(("bias",6),)))])


if __name__ == "__main__":
    main()
