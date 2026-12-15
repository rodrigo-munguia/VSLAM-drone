#!/usr/bin/env python3
"""Check native/bag equivalence and optionally observe DDS delivery."""

import argparse
from array import array
from collections import Counter, defaultdict
from hashlib import sha256

import json
from math import dist, fsum, hypot, sqrt
from pathlib import Path
from threading import Event
from time import monotonic

from webot_package.payload_ros import FRAMES, NSEC, TOPICS, Messages, calibration, stream
from webot_package.slam_payload import rotate


def fixture(path):
    """Validate the existing asymmetric rendered-projection and device fixture."""
    k = calibration({"width": 400, "height": 240, "horizontal_fov_rad": 1.57})["k"]
    points = ((-2, -2, .045), (-2, 2, .045), (2, -2, .045))
    errors, slant, attitude = [], [], []
    for line in path.open():
        row = json.loads(line)
        pose = row["camera_pose"]
        x, y, z, w = pose["quaternion_xyzw"]
        for target, centroid in zip(points, row.get("camera_centroids_rgb", [])):
            u, v, depth = rotate((-x,-y,-z,w), tuple(a-b for a,b in zip(target, pose["position_m"])))
            errors.append([k[0]*u/depth+k[2]-centroid[0], k[4]*v/depth+k[5]-centroid[1]])
        attitude.append(min(dist(row["ahrs"], row["pose"]["quaternion_xyzw"]),
                            dist(row["ahrs"], [-v for v in row["pose"]["quaternion_xyzw"]])))
        if row["tick"] <= 300 and "laser" in row:
            laser = row["laser_pose"]
            beam = rotate(laser["quaternion_xyzw"], (1, 0, 0))
            slant.append(abs(-laser["position_m"][2]/beam[2]-row["laser"]))
    maximum = max(hypot(*e) for e in errors)
    assert len(errors) == 12 and maximum < 2 and max(slant) < .001 and max(attitude) < 1e-5
    return {"reprojection_xy_px": errors, "rms_px": sqrt(fsum(a*a+b*b for a,b in errors)/len(errors)),
            "maximum_px": maximum, "max_laser_slant_error_m": max(slant),
            "max_ahrs_quaternion_error": max(attitude)}


def read_bag(path):
    from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(path), storage_id="mcap"), ConverterOptions("", ""))
    return reader


def digest_message(message, digest):
    # Use message fields because CDR alignment bytes are serializer-specific.
    def fields(value):
        if hasattr(value, "get_fields_and_field_types"):
            return [fields(getattr(value, key)) for key in value.get_fields_and_field_types()]
        if isinstance(value, (bytes, array)):
            data = value if isinstance(value, bytes) else value.tobytes()
            return sha256(data).hexdigest()
        if hasattr(value, "tolist"):
            return value.tolist()
        if isinstance(value, (list, tuple)):
            return [fields(item) for item in value]
        return value

    digest.update(json.dumps(fields(message), separators=(",", ":")).encode())


def verify(native_log, bag):
    from rclpy.serialization import deserialize_message, serialize_message

    with native_log.open() as file:
        native = json.loads(file.readline())
    trace = Path(native["payload"].get("trace", native_log))
    finished = Event()
    finished.set()
    expected = Messages(native)
    topics = dict(TOPICS, **{f"truth/{key}": f"/payload/truth/{key}/pose" for key in FRAMES})
    reader = read_bag(bag)
    counts, acquired, invalid, delays = Counter(), Counter(), Counter(), defaultdict(set)
    hashes, last_time = defaultdict(sha256), {}
    rows = 0
    # Equal-timestamp MCAP entries preserve write order in the sequential reader.
    for row in stream(trace, finished):
        assert row["tick"] == rows
        rows += 1
        available = round(row["webots_time_s"] * NSEC)
        assert available == row["tick"] * 8_000_000
        for key, sample in row.get("sensors", {}).items():
            period = native["sensors"]["effective_sampling_period_ms"][key] * 1_000_000
            assert sample["sequence"] == acquired[key]
            reference = round(sample["measurement_time_s"]*NSEC)
            assert reference == (acquired[key]+1)*period == sample["pose_tick"]*8_000_000
            assert available == round(sample["available_time_s"]*NSEC)
            delay = available-reference
            assert delay == (8_000_000 if key == "imu" else 0)
            delays[key].add(delay)
            acquired[key] += 1
            if not sample["valid"]:
                invalid[f"{key}:{sample.get('status', 'invalid')}"] += 1
        for key, message in expected.tick(row):
            assert reader.has_next(), ("missing bag entry", row["tick"], key)
            topic, data, bag_time = reader.read_next()
            assert (topic, bag_time) == (topics[key], available), (key, topic, available, bag_time)
            actual = deserialize_message(data, type(message))
            message = deserialize_message(serialize_message(message), type(message))
            digest_message(actual, hashes[topic])
            if key == "laser" and actual.range != actual.range and message.range != message.range:
                actual.range = message.range = 0.
            assert actual == message, (row["tick"], key)
            if hasattr(message, "header"):
                stamp = message.header.stamp
                measure_time = stamp.sec*NSEC + stamp.nanosec
                assert measure_time > last_time.get(key, -1)
                last_time[key] = measure_time
            counts[topic] += 1
    assert not reader.has_next(), "extra bag entries"
    for key, period in native["sensors"]["effective_sampling_period_ms"].items():
        available_ticks = rows - 1 - int(key == "imu")
        assert acquired[key] == available_ticks // (period//8)
    manifest = json.loads(native_log.with_name(native_log.name+".manifest.json").read_text())
    delivery = manifest["ros_payload"]["delivery"]
    assert manifest["status"] == "complete" and delivery["last_tick"] == rows-1
    assert {topics[k]:v for k,v in delivery["counts"].items()} == counts
    return {"ticks": rows, "terminal_time_s": (rows-1)*.008,
            "publication": delivery, "acquisition": dict(acquired), "invalid": dict(invalid),
            "period_ms": native["sensors"]["effective_sampling_period_ms"],
            "duplicate_timestamps": 0, "missing_acquisitions": 0, "max_stamp_pose_residual_ns": 0,
            "bag": dict(counts), "delay_ns": {k: sorted(v) for k,v in delays.items()},
            "payload_sha256_by_topic": {k: v.hexdigest() for k,v in hashes.items()}}


def listen(bag, output, seconds):
    """Collect replay counts and content through a second ROS participant."""
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rosidl_runtime_py.utilities import get_message

    reader = read_bag(bag)
    topics = {entry.name: entry.type for entry in reader.get_all_topics_and_types()}
    expected = Counter()
    while reader.has_next():
        topic, _, _ = reader.read_next()
        expected[topic] += 1
    rclpy.init()
    node = rclpy.create_node("payload_bag_verifier")
    counts, hashes = Counter(), defaultdict(sha256)

    def receiver(topic):
        def receive(message):
            counts[topic] += 1
            digest_message(message, hashes[topic])
        return receive

    try:
        for topic, type_name in topics.items():
            qos = QoSProfile(depth=256)
            if topic == "/tf_static":
                qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
            node.create_subscription(get_message(type_name), topic, receiver(topic), qos)
        output.with_suffix(".ready").touch()
        expires = monotonic()+seconds
        while counts != expected and monotonic() < expires:
            rclpy.spin_once(node, timeout_sec=.1)
        output.write_text(json.dumps({"received": dict(counts), "expected": dict(expected),
                                     "payload_sha256_by_topic": {k:v.hexdigest() for k,v in hashes.items()}},
                                    indent=2)+"\n")
        assert counts == expected, (counts, expected)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("campaign", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--fixture", type=Path)
    parser.add_argument("--projection", type=Path)
    parser.add_argument("--listen", type=Path, help="observe playback of this bag")
    parser.add_argument("--timeout", type=float, default=180)
    args = parser.parse_args()
    if args.listen:
        listen(args.listen, args.output, args.timeout)
        return
    result = {tag: verify(args.campaign/f"{tag}.jsonl", args.campaign/f"{tag}-bag")
              for tag in ("e1", "e2", "e3", "e4")}
    for tag, stats in result.items():
        replay = args.campaign/f"{tag}-replay.json"
        if replay.exists():
            received = json.loads(replay.read_text())
            assert received["received"] == stats["bag"]
            assert received["payload_sha256_by_topic"] == stats["payload_sha256_by_topic"]
            stats["replay"] = received["received"]
    if args.fixture:
        result["rendered_fixture"] = fixture(args.fixture)
    if args.projection:
        observations = json.loads(args.projection.read_text())
        errors = [hypot(*row["error_xy_px"]) for row in observations]
        assert len(errors) == 15 and max(errors) < 2
        result["wide_field_projection"] = {
            "rmse_px": sqrt(fsum(error**2 for error in errors)/len(errors)),
            "max_px": max(errors), "observations": observations,
        }
    args.output.write_text(json.dumps(result, indent=2)+"\n")


if __name__ == "__main__":
    main()
