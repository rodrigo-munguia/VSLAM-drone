#!/usr/bin/env python3
"""Extract backward attitude events with context (read-only)."""
import json
import sys

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions

BAG = (
    "/home/rmung/DEV/projects/uav_accelerator/runtime/slam_runs/reference/"
    "b1-20261202-160304/bag"
)
TOPIC = "/slam/attitude"


def stamp_ns(stamp):
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def main():
    r = SequentialReader()
    r.open(
        StorageOptions(uri=BAG, storage_id="mcap"),
        ConverterOptions("cdr", "cdr"),
    )
    Imu = get_message("sensor_msgs/msg/Imu")
    acq_history = []
    prev = None
    events = []
    idx = 0
    while r.has_next():
        topic, data, rec_t = r.read_next()
        if topic != TOPIC:
            continue
        msg = deserialize_message(data, Imu)
        a = stamp_ns(msg.header.stamp)
        if prev is not None and a < prev:
            lo = max(0, len(acq_history) - 3)
            events.append(
                {
                    "index": idx,
                    "prev_acq_ns": prev,
                    "acq_ns": a,
                    "jump_ns": prev - a,
                    "rec_ns": int(rec_t),
                    "prev_rec_ns": acq_history[-1][1] if acq_history else None,
                    "context_before": [
                        {"acq_ns": acq_history[j][0], "rec_ns": acq_history[j][1]}
                        for j in range(lo, len(acq_history))
                    ],
                    "q": [
                        msg.orientation.x,
                        msg.orientation.y,
                        msg.orientation.z,
                        msg.orientation.w,
                    ],
                }
            )
        acq_history.append((a, int(rec_t)))
        if len(acq_history) > 10:
            acq_history.pop(0)
        prev = a
        idx += 1
    print(json.dumps({"events": events, "total_messages": idx}, indent=2))


if __name__ == "__main__":
    main()