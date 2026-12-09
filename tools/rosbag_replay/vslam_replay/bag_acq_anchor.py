"""Acquisition-time anchor: map bag timeline start to header.stamp seconds."""
from __future__ import annotations

import json
from pathlib import Path


def read_first_stamp_acq_s(bag_uri: str | Path, topic: str = "/slam/camera2/image") -> float:
    from vslam_replay.bag_io import load_bag_metadata, open_sequential_reader
    from rosidl_runtime_py.utilities import get_message
    from rclpy.serialization import deserialize_message

    meta = load_bag_metadata(bag_uri)
    reader = open_sequential_reader(meta)
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if topic not in types:
        raise RuntimeError(f"topic {topic} not in bag")
    Msg = get_message(types[topic])
    while reader.has_next():
        tname, data, _ = reader.read_next()
        if tname != topic:
            continue
        msg = deserialize_message(data, Msg)
        return float(msg.header.stamp.sec) + 1e-9 * float(msg.header.stamp.nanosec)
    raise RuntimeError("bag has no messages on topic")


def acq_to_start_offset_s(bag_uri: str | Path, seek_acq_s: float, topic: str = "/slam/camera2/image") -> float:
    """ros2 bag play --start-offset relative to bag start (recording timeline)."""
    t0 = read_first_stamp_acq_s(bag_uri, topic)
    return max(0.0, float(seek_acq_s) - t0)


def cache_anchor(path: Path, bag_uri: str | Path, topic: str = "/slam/camera2/image") -> dict:
    t0 = read_first_stamp_acq_s(bag_uri, topic)
    doc = {"bag_uri": str(bag_uri), "topic": topic, "first_stamp_acq_s": t0}
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(doc, indent=2), encoding="utf-8")
    return doc