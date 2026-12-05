"""Write small synthetic bags for validator tests (rosbag2_py)."""
from __future__ import annotations

import math
import shutil
from pathlib import Path
from typing import Dict, List, Optional, Tuple

from rclpy.serialization import serialize_message
from std_msgs.msg import Header
from builtin_interfaces.msg import Time
from sensor_msgs.msg import CameraInfo, Image, Imu, Range
from mavros_msgs.msg import Altitude


def _t(sec: int, nsec: int = 0) -> Time:
    msg = Time()
    msg.sec = sec
    msg.nanosec = nsec
    return msg


def _imu(sec: int, nsec: int = 0, quat=(0.0, 0.0, 0.0, 1.0)) -> Imu:
    m = Imu()
    m.header = Header(stamp=_t(sec, nsec), frame_id="imu")
    m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w = quat
    m.orientation_covariance[0] = 0.01
    return m


def _image(sec: int, w: int = 40, h: int = 30) -> Image:
    m = Image()
    m.header = Header(stamp=_t(sec), frame_id="cam")
    m.height = h
    m.width = w
    m.encoding = "mono8"
    m.step = w
    m.data = bytes([0] * (w * h))
    return m


def _cam_info(sec: int, w: int = 40, h: int = 30) -> CameraInfo:
    m = CameraInfo()
    m.header = Header(stamp=_t(sec), frame_id="cam")
    m.width = w
    m.height = h
    fx, fy, cx, cy = 100.0, 100.0, w / 2, h / 2
    m.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
    m.d = [0.0, 0.0, 0.0, 0.0, 0.0]
    m.distortion_model = "plumb_bob"
    m.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    m.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    return m


def _alt(sec: int, rel: float = 2.0) -> Altitude:
    m = Altitude()
    m.header = Header(stamp=_t(sec), frame_id="alt")
    m.relative = float(rel)
    return m


def _range(sec: int, rng: float = 2.0) -> Range:
    m = Range()
    m.header = Header(stamp=_t(sec), frame_id="rng")
    m.range = rng
    m.min_range = 0.1
    m.max_range = 100.0
    return m


def write_bag(
    uri: Path,
    topics_msgs: Dict[str, List[Tuple[str, object]]],
    storage_id: str = "mcap",
    log_times_ns: Optional[Dict[Tuple[str, int], int]] = None,
) -> None:
    """topics_msgs: topic_name -> list of (type_name, msg)."""
    from rosbag2_py import ConverterOptions, SequentialWriter, StorageOptions, TopicMetadata

    if uri.exists():
        shutil.rmtree(uri)
    writer = SequentialWriter()
    writer.open(
        StorageOptions(uri=str(uri), storage_id=storage_id),
        ConverterOptions("cdr", "cdr"),
    )
    registered = {}
    next_id = 0
    msg_index: Dict[str, int] = {}
    for topic, items in topics_msgs.items():
        for type_name, msg in items:
            if topic not in registered:
                next_id += 1
                writer.create_topic(
                    TopicMetadata(
                        next_id,
                        topic,
                        type_name,
                        "cdr",
                    )
                )
                registered[topic] = type_name
            idx = msg_index.get(topic, 0)
            msg_index[topic] = idx + 1
            key = (topic, idx)
            log_ns = (
                log_times_ns[key]
                if log_times_ns and key in log_times_ns
                else msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            )
            writer.write(topic, serialize_message(msg), log_ns)


def minimal_valid_bag(uri: Path) -> Path:
    msgs = {}
    for i in range(5):
        t = i + 1
        msgs.setdefault("/cam/image", []).append(("sensor_msgs/msg/Image", _image(t)))
        msgs.setdefault("/cam/camera_info", []).append(
            ("sensor_msgs/msg/CameraInfo", _cam_info(t))
        )
        msgs.setdefault("/imu", []).append(("sensor_msgs/msg/Imu", _imu(t, i * 10**7)))
        msgs.setdefault("/alt", []).append(("mavros_msgs/msg/Altitude", _alt(t)))
        msgs.setdefault("/rng", []).append(("sensor_msgs/msg/Range", _range(t)))
    write_bag(uri, msgs)
    return uri