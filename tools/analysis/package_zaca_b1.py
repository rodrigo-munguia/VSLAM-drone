#!/usr/bin/env python3
"""Package committed Zaca B1 acquisition records using the native V1 contract."""
import argparse
from collections import Counter
from datetime import datetime, timezone
from hashlib import file_digest
import json
from math import atan2, degrees, hypot, pi
from statistics import median
from pathlib import Path
import subprocess

from geometry_msgs.msg import TransformStamped
from mavros_msgs.msg import Altitude
from nav_msgs.msg import Odometry
from rclpy.serialization import serialize_message
from tf2_msgs.msg import TFMessage
import yaml

from webot_package.mission_result_adapters import quaternion
from webot_package.payload_ros import TOPICS as PAYLOAD_TOPICS
from webot_package.payload_ros import Messages, assign, open_mcap, stamp
from webot_package.slam_payload import Pose, _inverse, rotate

BODY = "base_link"
WORLD = "truth_enu"
TOPICS = {
    **{key: topic for key, topic in PAYLOAD_TOPICS.items() if key != "clock"},
    "alt": "/payload/altitude", "gt": "/payload/truth/odom",
}
FRAMES = {"camera": "payload_camera_optical", "info": "payload_camera_optical",
          "ahrs": "payload_ahrs", "imu": "payload_imu", "laser": "payload_camera_optical",
          "alt": BODY, "gt": WORLD, "static": BODY}
SENSORS = {
    "camera": ("cam_nadir_480x270", "monocular_camera"),
    "info": ("cam_nadir_480x270_info", "camera_info"),
    "ahrs": ("ahrs0", "attitude"), "imu": ("imu0", "raw_imu"),
    "laser": ("range0", "downward_range"), "alt": ("alt0", "relative_altitude"),
    "gt": ("gt0", "ground_truth_odometry"), "static": ("tf0", "tf_static"),
}


def body_pose(row):
    return Pose(row["webots_position"], quaternion(row["webots_orientation"]))


def pose_fields(pose):
    q = pose.quaternion_xyzw
    axes = [rotate(q, axis) for axis in ((1, 0, 0), (0, 1, 0), (0, 0, 1))]
    return {
        "translation_m": list(pose.position_m),
        "rotation_xyzw": list(q),
        "rotation_matrix_row_major": [v for row in zip(*axes) for v in row],
    }


def calibration(messages, first):
    actual = first["payload"]["actual"]
    body = body_pose(first)
    inertial = pose_fields(body.inverse().compose(Pose(**actual["ahrs"])))
    optical_pose = body.inverse().compose(Pose(**actual["camera"]))
    optical = pose_fields(optical_pose)
    laser_position = body.inverse().compose(Pose(**actual["laser"])).position_m
    if any(abs(a - b) > 1e-7 for a, b in zip(laser_position, optical_pose.position_m)):
        raise ValueError("laser and optical frames are not co-located")
    i = messages.info
    sensors = {
        "cam_nadir_480x270": {
            "model": "pinhole", "image_geometry": "raw", "width": i["width"], "height": i["height"],
            "fx": i["k"][0], "fy": i["k"][4], "cx": i["k"][2], "cy": i["k"][5],
            "distortion_model": i["distortion_model"], "D": i["d"], "intrinsics_in_bag": True,
            "optical_frame": FRAMES["camera"], "parent_frame": BODY, "T_parent_child": optical,
        },
        "range0": {"quantity": "slant_range", "frame": FRAMES["laser"], "parent_frame": BODY,
                   "T_parent_child": optical, "axis_in_sensor": [0., 0., 1.],
                   "min_range_m": .1, "max_range_m": 150., "invalid_policy": "omit"},
    }
    for key, quantity in (("imu", "raw_imu"), ("ahrs", "ahrs_orientation")):
        sensors[SENSORS[key][0]] = {"imu_frame": FRAMES[key], "orientation_frame": FRAMES[key],
                                    "orientation_convention": "enu_flu", "quantity": quantity,
                                    "T_parent_child": inertial}
    return {"schema_id": "ros2-uav-slam-calibration/1.0.0", "body_frame": BODY,
            "tf_authority": "both", "intrinsics_authority": "both", "sensors": sensors}


def records(messages, row, initial_z):
    tick = row["tick"]
    ns = tick * 8_000_000
    for key, sample in row.get("sensors", {}).items():
        if sample["valid"]:
            yield from messages.convert(key, sample)
    if tick and tick % 3 == 0:
        pose = body_pose(row)
        v = row["aircraft_velocity"]
        inv = _inverse(pose.quaternion_xyzw)
        gt = Odometry()
        stamp(gt.header.stamp, ns)
        gt.header.frame_id, gt.child_frame_id = WORLD, BODY
        assign(gt.pose.pose.position, pose.position_m)
        assign(gt.pose.pose.orientation, pose.quaternion_xyzw)
        assign(gt.twist.twist.linear, rotate(inv, v[:3]))
        assign(gt.twist.twist.angular, rotate(inv, v[3:]))
        yield "gt", gt
    if tick and tick % 12 == 0:
        unavailable = float("nan")
        alt = Altitude(monotonic=unavailable, amsl=unavailable, local=unavailable,
                       terrain=unavailable, bottom_clearance=unavailable)
        stamp(alt.header.stamp, ns)
        alt.header.frame_id = BODY
        alt.relative = row["webots_position"][2] - initial_z
        yield "alt", alt


def static_transforms(cal):
    msg = TFMessage()
    for key in ("camera", "ahrs", "imu"):
        pose = cal["sensors"][SENSORS[key][0]]["T_parent_child"]
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = BODY, FRAMES[key]
        assign(tf.transform.translation, pose["translation_m"])
        assign(tf.transform.rotation, pose["rotation_xyzw"])
        msg.transforms.append(tf)
    return msg


def dump(path, data):
    path.write_text(yaml.safe_dump(data, sort_keys=False))


def unified_inputs(work):
    manifest = json.loads((work / "flight.jsonl.manifest.json").read_text())
    with (work / "flight.jsonl").open() as source:
        native = json.loads(next(source))
        ticks = {}
        terminal = None
        for line in source:
            row = json.loads(line)
            if row["record"] == "tick":
                ticks[row["tick"]] = row
            elif row["record"] == "terminal":
                terminal = row
    last = max(ticks)
    delivery = manifest["ros_payload"]["delivery"]
    if (manifest["status"] != "complete" or not terminal or terminal["status"] != "complete"
            or terminal["flight_phase"] != "landed" or terminal["motors_armed"]
            or delivery["last_tick"] != last or not ticks[last]["mixed"]["ground_contact"]):
        raise ValueError("unified acquisition must finish landed with complete payload delivery")

    def item(row):
        return (row.get("projection") or {}).get("sample", {}).get("source_item_id")

    def event_tick(name, identifier):
        return next(tick for tick, row in ticks.items()
                    if any(e["event"] == name and e.get("item") == identifier
                           for e in row["mixed"]["events"]))

    scoring_start = next(tick for tick, row in ticks.items() if item(row) == "score-south")
    scoring_stop = next(tick for tick, row in ticks.items()
                        if tick > scoring_start and item(row) == "exit-heading-north")
    if not any("lap_completed" in ticks[t]["events"] for t in range(scoring_start, scoring_stop + 1)):
        raise ValueError("native scoring lap was not completed")
    # Six seconds immediately before scoring, on the 8 ms committed tick lattice.
    preparation = [ticks[t] for t in range(scoring_start - 750, scoring_start)]
    speeds = [hypot(*row["velocity"][:2]) for row in preparation]
    yaw_errors = [abs(degrees(row["tangent_heading"]["error"])) for row in preparation]
    course_errors = []
    for row in preparation:
        vx, vy = row["velocity"][:2]
        error = atan2(vy, vx) - row["heading_ref"]
        course_errors.append(abs(degrees((error + pi) % (2 * pi) - pi)))
    if (any(item(row) != "straight-preparation" or row["phase"] != "tracking" for row in preparation)
            or min(speeds) < 4 or max(speeds) > 6 or max(course_errors + yaw_errors) > 15):
        raise ValueError("the committed preparation interval lacks established straight cruise")
    scoring = [ticks[t] for t in range(scoring_start, scoring_stop)]
    if any(row["phase"] != "tracking" or not (item(row) or "").startswith("score-")
           or hypot(*row["velocity"][:2]) < 1 for row in scoring):
        raise ValueError("scoring was not continuous across the authored circuit")

    marks = [
        ("takeoff_start", event_tick("takeoff_started", "entrance-lift")),
        ("altitude_reached", event_tick("takeoff_completed", "entrance-lift")),
        ("mission_start", next(t for t, row in ticks.items()
                               if any(e["event"] == "block_started" for e in row["mixed"]["events"]))),
        ("x_sensor_preroll_start", scoring_start - 750),
        ("estimation_start", scoring_start - 375),
        ("x_preparation_end", scoring_start),
        ("x_scoring_start", scoring_start),
        ("estimation_stop", scoring_stop),
        ("x_scoring_end", scoring_stop),
        ("landing_start", event_tick("landing_started", "entrance-land")),
        ("landing_complete", event_tick("landing_completed", "entrance-land")),
    ]
    events = [{"type": name, "time_ns": tick * 8_000_000,
               **({"interval_id": 0} if name.startswith("estimation_") else {})} for name, tick in marks]
    metrics = {"preparation_speed_min_mps": min(speeds), "preparation_speed_max_mps": max(speeds),
               "preparation_yaw_max_deg": max(yaw_errors), "preparation_course_max_deg": max(course_errors),
               "scoring_distance_m": sum(hypot(b["position"][0]-a["position"][0],
                                               b["position"][1]-a["position"][1])
                                         for a, b in zip(scoring, scoring[1:] + [ticks[scoring_stop]])),
               "scoring_duration_s": (scoring_stop - scoring_start) * .008,
               "scoring_speed_peak_mps": max(hypot(*r["velocity"][:2]) for r in scoring),
               "scoring_speed_median_mps": median(hypot(*r["velocity"][:2]) for r in scoring)}
    provenance = {"mission_inputs": manifest["inputs"], "native_flight_terminal": terminal,
                  "preparation_and_scoring": metrics,
                  "external_xy": "No independent navigation observation stream was acquired."}
    return native, events, provenance, last


def package(work, output, *, unified=False):
    if unified:
        native, events, flight_provenance, final_tick = unified_inputs(work)
    else:
        events = json.loads((work / "flight-events.json").read_text())
        if events[-1]["type"] != "landing_complete":
            raise ValueError("acquisition did not reach landing completion")
        settled = next(event["time_ns"] for event in events if event["type"] == "x_sensor_preroll_start")
        events.append({"time_ns": settled, "type": "hover_established"})
        native = json.loads((work / "native.json").read_text())
        flight_provenance, final_tick = {}, None
    events.sort(key=lambda event: (event["time_ns"], event["type"].startswith("x_"), event["type"]))
    messages = Messages(native, image_encoding="mono8")
    types = {**messages.types, "alt": Altitude, "gt": Odometry}
    output.mkdir()
    counts = Counter()
    with Path(native["payload"]["trace"]).open() as trace:
        first = json.loads(next(trace))
        cal = calibration(messages, first)
        writer = open_mcap(output / "bag", TOPICS, types)
        try:
            writer.write(TOPICS["static"], serialize_message(static_transforms(cal)), 0)
            counts["static"] += 1
            tick = 0
            for tick, line in enumerate(trace, 1):
                row = json.loads(line)
                if row["tick"] != tick:
                    raise ValueError(f"noncontiguous simulation trace at tick {tick}")
                for key, message in records(messages, row, first["webots_position"][2]):
                    message.header.frame_id = FRAMES[key]
                    writer.write(TOPICS[key], serialize_message(message), tick * 8_000_000)
                    counts[key] += 1
            if final_tick is not None and tick != final_tick:
                raise ValueError("payload trace does not end at the committed landed tick")
        finally:
            writer.close()
    sensors = []
    for key, (identifier, role) in SENSORS.items():
        cls = types[key]
        sensor = {"id": identifier, "role": role, "topic": TOPICS[key],
                  "type": cls.__module__.split(".")[0] + "/msg/" + cls.__name__,
                  "frame": FRAMES[key], "qos_reliability": "reliable"}
        if key in ("camera", "info", "laser", "imu", "ahrs", "alt"):
            sensor["parent_frame"] = BODY
        if key in ("camera", "info", "laser", "imu", "ahrs"):
            sensor["calibration_ref"] = SENSORS["camera"][0] if key == "info" else identifier
        if key == "info":
            sensor["pair"] = SENSORS["camera"][0]
        if key == "alt":
            sensor["altitude"] = {"quantity": "relative_height", "source": "other",
                                  "reference": "local_origin", "positive": "up", "field": "relative"}
            sensor["notes"] = "Directly simulated altitude from Webots body height relative to spawn."
        sensors.append(sensor)
    schema = "ros2-uav-slam-dataset/1.0.0"
    dump(output / "dataset.yaml", {
        "schema_id": schema, "dataset_id": output.name, "created_utc": datetime.now(timezone.utc).isoformat(),
        "source": {"kind": "webots", "system": "VSLAM-drone", "vehicle": "Mavic2Pro",
                   "plant": "Webots rigid-body physics"},
        "recording": {"class": "complete_flight"}, "bag": {"path": "bag", "storage": "mcap"},
        "clock": {"acquisition": {"name": "acquisition", "epoch": "sim_zero", "stamp_field": "header.stamp"},
                  "bag_storage": {"field": "recv_timestamp", "relation_to_acquisition": "transport_delay"},
                  "playback": {"player_clock_follows": "bag_storage"}},
        "frames": {"body": BODY, "world": WORLD,
                   "convention": {"body": "flu", "world": "enu", "camera_optical": "ros_optical"}},
        "capabilities": ["monocular_visual", "raw_imu", "attitude", "downward_range",
                         "relative_altitude", "ground_truth", "tf_tree"],
        "sensors": sensors, "ground_truth": {"sensor_id": "gt0"}, "calibration": "calibration.yaml",
        "events": "events.yaml", "integrity": "integrity.yaml",
    })
    dump(output / "calibration.yaml", cal)
    dump(output / "events.yaml", {"schema_id": "ros2-uav-slam-events/1.0.0",
                                 "clock_domain": "acquisition", "events": events})
    dump(output / "provenance.yaml", {
        "producer": "VSLAM-drone tools/analysis/package_zaca_b1.py",
        **flight_provenance,
        "git_revision": subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip(),
        "world_sha256": native["world_sha256"], "configuration": native["sensors"]["configuration"],
        "imu": native["sensors"]["imu"], "estimator_executed": False,
        "image_encoding": "mono8 luminance from the native RGB camera, without resampling",
        "T_imu_camera": pose_fields(
            Pose(**first["payload"]["actual"]["ahrs"]).inverse().compose(
                Pose(**first["payload"]["actual"]["camera"])
            )
        ),
        "altitude_model": "direct simulator body height relative to the initial vehicle pose",
    })
    hashes = {}
    for path in sorted(output.rglob("*")):
        if path.is_file():
            with path.open("rb") as file:
                hashes[str(path.relative_to(output))] = file_digest(file, "sha256").hexdigest()
    dump(output / "integrity.yaml", {"schema_id": schema, "counts_by_topic": {
        TOPICS[key]: counts[key] for key in TOPICS}, "files_sha256": hashes})
    print(dict(counts))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("work", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--unified", action="store_true", help="use the unified runner flight log and manifest")
    args = parser.parse_args()
    package(args.work, args.output, unified=args.unified)
