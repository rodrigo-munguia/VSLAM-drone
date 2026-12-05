#!/usr/bin/env python3
"""Read-only UAV bag audit for REPLAY-B1b (stdout JSON + tables)."""
from __future__ import annotations

import json
import math
import sys
from collections import defaultdict
from dataclasses import asdict, dataclass, field
from typing import Any, Dict, List, Optional, Tuple

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions


BAG = (
    "/home/rmung/DEV/projects/uav_accelerator/runtime/slam_runs/reference/"
    "b1-20261202-160304/bag"
)

CAMERAS = [
    ("/slam/camera/image", "/slam/camera/camera_info"),
    ("/slam/camera2/image", "/slam/camera2/camera_info"),
]

STREAMS = [
    "/slam/camera/image",
    "/slam/camera/camera_info",
    "/slam/camera2/image",
    "/slam/camera2/camera_info",
    "/slam/attitude",
    "/slam/isaac/altitude",
    "/slam/range",
    "/tf_static",
]


def stamp_ns(stamp) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def open_reader(uri: str) -> SequentialReader:
    r = SequentialReader()
    r.open(
        StorageOptions(uri=uri, storage_id="mcap"),
        ConverterOptions("cdr", "cdr"),
    )
    return r


def interval_stats(stamps: List[int]) -> Dict[str, Any]:
    if len(stamps) < 2:
        return {"count": len(stamps)}
    dts = [stamps[i] - stamps[i - 1] for i in range(1, len(stamps))]
    backward = sum(1 for i in range(1, len(stamps)) if stamps[i] < stamps[i - 1])
    dup = sum(1 for i in range(1, len(stamps)) if stamps[i] == stamps[i - 1])
    mean_dt = sum(dts) / len(dts)
    s = sorted(dts)
    return {
        "count": len(stamps),
        "first_ns": stamps[0],
        "last_ns": stamps[-1],
        "duration_ns": stamps[-1] - stamps[0],
        "mean_hz": 1e9 / mean_dt if mean_dt > 0 else None,
        "mean_interval_ns": mean_dt,
        "median_interval_ns": float(s[len(s) // 2]),
        "min_interval_ns": min(dts),
        "max_interval_ns": max(dts),
        "backward_steps": backward,
        "duplicate_steps": dup,
    }


@dataclass
class BackEvent:
    topic: str
    index: int
    prev_acq_ns: int
    acq_ns: int
    jump_ns: int
    prev_rec_ns: int
    rec_ns: int


def main() -> int:
    reader = open_reader(BAG)
    types: Dict[str, Any] = {}
    acq: Dict[str, List[int]] = defaultdict(list)
    rec: Dict[str, List[int]] = defaultdict(list)
    acq_rec_pairs: Dict[str, List[Tuple[int, int]]] = defaultdict(list)
    backward_events: List[BackEvent] = []
    prev_acq: Dict[str, int] = {}
    prev_rec: Dict[str, int] = {}

    cam_meta: Dict[str, Dict[str, Any]] = {}
    tf_payloads: List[Any] = []

    while reader.has_next():
        topic, data, rec_t = reader.read_next()
        if topic not in STREAMS:
            continue
        if topic == "/tf_static":
            if "tf2_msgs/msg/TFMessage" not in types:
                types["tf2_msgs/msg/TFMessage"] = get_message("tf2_msgs/msg/TFMessage")
            msg = deserialize_message(data, types["tf2_msgs/msg/TFMessage"])
            tf_payloads.append(msg)
            continue

        if topic.endswith("/image"):
            tname = "sensor_msgs/msg/Image"
        elif topic.endswith("/camera_info"):
            tname = "sensor_msgs/msg/CameraInfo"
        elif topic == "/slam/attitude":
            tname = "sensor_msgs/msg/Imu"
        elif topic == "/slam/isaac/altitude":
            tname = "mavros_msgs/msg/Altitude"
        elif topic == "/slam/range":
            tname = "sensor_msgs/msg/Range"
        else:
            continue

        if tname not in types:
            types[tname] = get_message(tname)
        msg = deserialize_message(data, types[tname])
        if not hasattr(msg, "header"):
            continue
        a = stamp_ns(msg.header.stamp)
        acq[topic].append(a)
        rec[topic].append(int(rec_t))
        acq_rec_pairs[topic].append((a, int(rec_t)))

        if topic in prev_acq and a < prev_acq[topic]:
            backward_events.append(
                BackEvent(
                    topic=topic,
                    index=len(acq[topic]) - 1,
                    prev_acq_ns=prev_acq[topic],
                    acq_ns=a,
                    jump_ns=prev_acq[topic] - a,
                    prev_rec_ns=prev_rec[topic],
                    rec_ns=int(rec_t),
                )
            )
        prev_acq[topic] = a
        prev_rec[topic] = int(rec_t)

        if topic.endswith("/image") and topic not in cam_meta:
            cam_meta[topic] = {
                "encoding": msg.encoding,
                "width": msg.width,
                "height": msg.height,
                "frame_id": msg.header.frame_id,
            }
        if topic.endswith("/camera_info"):
            d = list(msg.d) + [0.0] * (5 - len(msg.d))
            cam_meta.setdefault(topic, {})
            cam_meta[topic].update(
                {
                    "width": msg.width,
                    "height": msg.height,
                    "frame_id": msg.header.frame_id,
                    "distortion_model": msg.distortion_model,
                    "k": list(msg.k),
                    "d": d[:5],
                    "fx": msg.k[0],
                    "fy": msg.k[4],
                    "cx": msg.k[2],
                    "cy": msg.k[5],
                }
            )

    def clock_correlation(topic: str) -> Dict[str, Any]:
        pairs = acq_rec_pairs[topic]
        if len(pairs) < 2:
            return {}
        d_acq = [pairs[i][0] - pairs[i - 1][0] for i in range(1, len(pairs))]
        d_rec = [pairs[i][1] - pairs[i - 1][1] for i in range(1, len(pairs))]
        errs = [abs(a - r) for a, r in zip(d_acq, d_rec)]
        offsets = [r - a for a, r in pairs]
        return {
            "offset_first_ns": offsets[0],
            "offset_last_ns": offsets[-1],
            "offset_span_ns": max(offsets) - min(offsets),
            "mean_delta_error_ns": sum(errs) / len(errs),
            "max_delta_error_ns": max(errs),
            "acq_duration_ns": pairs[-1][0] - pairs[0][0],
            "rec_duration_ns": pairs[-1][1] - pairs[0][1],
            "duration_ratio": (pairs[-1][1] - pairs[0][1])
            / max(1, pairs[-1][0] - pairs[0][0]),
        }

    # camera comparison
    cams_out = []
    for img, ci in CAMERAS:
        m = cam_meta.get(img, {})
        cams_out.append(
            {
                "image_topic": img,
                "camera_info_topic": ci,
                "pixels": (m.get("width", 0) or 0) * (m.get("height", 0) or 0),
                "image": m,
                "camera_info": cam_meta.get(ci, {}),
                "timing": interval_stats(acq.get(img, [])),
            }
        )
    cams_out.sort(key=lambda x: x["pixels"])

    selected = cams_out[0]

  # tf
    tf_edges = []
    for msg in tf_payloads:
        for t in msg.transforms:
            tr = t.transform.translation
            rot = t.transform.rotation
            tf_edges.append(
                {
                    "parent": t.header.frame_id,
                    "child": t.child_frame_id,
                    "t": (tr.x, tr.y, tr.z),
                    "q": (rot.x, rot.y, rot.z, rot.w),
                }
            )

    out = {
        "bag": BAG,
        "cameras_ranked_low_res_first": cams_out,
        "selected_low_res": selected,
        "stream_timing": {t: interval_stats(acq[t]) for t in acq},
        "clock_correlation": {t: clock_correlation(t) for t in acq if acq[t]},
        "backward_events": [asdict(e) for e in backward_events],
        "tf_static": tf_edges,
    }
    print(json.dumps(out, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())