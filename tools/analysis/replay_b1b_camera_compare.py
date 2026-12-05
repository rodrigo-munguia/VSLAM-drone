#!/usr/bin/env python3
"""Compare both cameras — first/last samples + full timing (read-only)."""
import json
from collections import defaultdict

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions

BAG = (
    "/home/rmung/DEV/projects/uav_accelerator/runtime/slam_runs/reference/"
    "b1-20261202-160304/bag"
)


def stamp_ns(stamp):
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def stats(stamps):
    if len(stamps) < 2:
        return {"n": len(stamps)}
    dts = [stamps[i] - stamps[i - 1] for i in range(1, len(stamps))]
    return {
        "n": len(stamps),
        "first_ns": stamps[0],
        "last_ns": stamps[-1],
        "dur_s": (stamps[-1] - stamps[0]) / 1e9,
        "mean_hz": 1e9 / (sum(dts) / len(dts)),
        "median_dt_ms": sorted(dts)[len(dts) // 2] / 1e6,
        "backward": sum(1 for i in range(1, len(stamps)) if stamps[i] < stamps[i - 1]),
    }


def main():
    topics = {
        "/slam/camera/image": "sensor_msgs/msg/Image",
        "/slam/camera/camera_info": "sensor_msgs/msg/CameraInfo",
        "/slam/camera2/image": "sensor_msgs/msg/Image",
        "/slam/camera2/camera_info": "sensor_msgs/msg/CameraInfo",
    }
    types = {v: get_message(v) for v in set(topics.values())}
    stamps = defaultdict(list)
    meta = {}
    r = SequentialReader()
    r.open(StorageOptions(uri=BAG, storage_id="mcap"), ConverterOptions("cdr", "cdr"))
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic not in topics:
            continue
        msg = deserialize_message(data, types[topics[topic]])
        stamps[topic].append(stamp_ns(msg.header.stamp))
        if topic not in meta:
            if hasattr(msg, "width"):
                meta[topic] = {
                    "width": msg.width,
                    "height": msg.height,
                    "encoding": getattr(msg, "encoding", None),
                    "frame_id": msg.header.frame_id,
                }
            if hasattr(msg, "k"):
                meta[topic] = {
                    **meta.get(topic, {}),
                    "width": msg.width,
                    "height": msg.height,
                    "frame_id": msg.header.frame_id,
                    "fx": msg.k[0],
                    "fy": msg.k[4],
                    "cx": msg.k[2],
                    "cy": msg.k[5],
                    "d": list(msg.d)[:5],
                    "model": msg.distortion_model,
                }
    out = []
    for img, ci in (
        ("/slam/camera/image", "/slam/camera/camera_info"),
        ("/slam/camera2/image", "/slam/camera2/camera_info"),
    ):
        mi = meta.get(img, {})
        out.append(
            {
                "image_topic": img,
                "camera_info_topic": ci,
                "pixels": mi.get("width", 0) * mi.get("height", 0),
                "image_meta": mi,
                "camera_info_meta": meta.get(ci, {}),
                "image_timing": stats(stamps[img]),
            }
        )
    out.sort(key=lambda x: x["pixels"])
    print(json.dumps({"cameras_low_res_first": out}, indent=2))


if __name__ == "__main__":
    main()