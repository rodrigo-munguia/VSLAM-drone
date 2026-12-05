"""Bag discovery / --inspect output."""
from __future__ import annotations

from typing import Any, Dict, List, Optional

from vslam_replay.bag_io import BagMetadata
from vslam_replay.contract import STREAM_TYPES


ROLE_HINTS = {
    "monocular_camera": ("sensor_msgs/msg/Image", "image"),
    "camera_calibration": ("sensor_msgs/msg/CameraInfo", "camera_info"),
    "imu_attitude": ("sensor_msgs/msg/Imu", "imu attitude"),
    "altitude_relative": ("mavros_msgs/msg/Altitude", "altitude"),
    "fluid_pressure": ("sensor_msgs/msg/FluidPressure", "pressure"),
    "downward_range": ("sensor_msgs/msg/Range", "range"),
    "body_velocity": (
        "geometry_msgs/msg/TwistWithCovarianceStamped",
        "velocity",
    ),
    "ground_truth_odom": ("nav_msgs/msg/Odometry", "truth odom"),
    "ground_truth_point": ("geometry_msgs/msg/PointStamped", "truth point"),
}


def suggest_roles(meta: BagMetadata) -> Dict[str, List[str]]:
    """Informational only — may list multiple candidates per role."""
    out: Dict[str, List[str]] = {role: [] for role in STREAM_TYPES}
    for topic in meta.topics:
        for role, (typ, _kw) in ROLE_HINTS.items():
            if topic.message_type == typ:
                out[role].append(topic.name)
    return out


def inspect_dict(meta: BagMetadata) -> Dict[str, Any]:
    clock_topics = [t.name for t in meta.topics if t.name == "/clock" or "clock" in t.name.lower()]
    cal_topics = [
        t.name
        for t in meta.topics
        if t.message_type == "sensor_msgs/msg/CameraInfo"
    ]
    return {
        "bag_uri": str(meta.uri),
        "storage_format": meta.storage_identifier,
        "duration_ns": meta.duration_ns,
        "duration_s": meta.duration_ns / 1e9,
        "starting_time_ns": meta.starting_time_ns,
        "message_count": meta.message_count,
        "topics": [
            {
                "name": t.name,
                "type": t.message_type,
                "message_count": t.message_count,
            }
            for t in meta.topics
        ],
        "calibration_topics": cal_topics,
        "clock_topics": clock_topics,
        "role_candidates": suggest_roles(meta),
    }


def format_inspect_text(data: Dict[str, Any]) -> str:
    lines = [
        f"Bag: {data['bag_uri']}",
        f"Storage: {data['storage_format']}",
        f"Duration: {data['duration_s']:.3f} s",
        f"Messages (metadata): {data['message_count']}",
        "",
        "Topics:",
    ]
    for t in data["topics"]:
        lines.append(
            f"  {t['name']}  [{t['type']}]  count={t['message_count']}"
        )
    if data.get("clock_topics"):
        lines.extend(["", "Clock-related topics:", *("  " + c for c in data["clock_topics"])])
    lines.extend(["", "Calibration topics:", *("  " + c for c in data.get("calibration_topics", []))])
    lines.append("")
    lines.append("Candidate roles (informational — operator must choose explicitly):")
    for role, topics in data.get("role_candidates", {}).items():
        if topics:
            lines.append(f"  {role}: {', '.join(topics)}")
    return "\n".join(lines)