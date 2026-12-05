"""Global chronological ordering tie-break for dataset preparation."""
from __future__ import annotations

ROLE_PRIORITY = {
    "imu_attitude": 0,
    "camera_calibration": 10,
    "downward_range": 20,
    "altitude_relative": 25,
    "monocular_camera": 30,
    "ground_truth_odom": 40,
}


def topic_priority(topic: str, topic_to_role: dict[str, str]) -> int:
    role = topic_to_role.get(topic, "")
    if topic == "/tf_static":
        return 5
    return ROLE_PRIORITY.get(role, 50)


def sort_key(acq_ns: int, topic: str, topic_to_role: dict[str, str], seq: int) -> tuple:
    return (acq_ns, topic_priority(topic, topic_to_role), seq)