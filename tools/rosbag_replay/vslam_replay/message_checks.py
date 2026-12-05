"""Per-message validation against contract."""
from __future__ import annotations

import math
from typing import Optional, Tuple

from vslam_replay.bag_io import stamp_to_ns, stamp_valid
from vslam_replay.camera_cal import map_camera_info

try:
    from sensor_msgs.msg import Image, Imu, Range, FluidPressure, CameraInfo
    from mavros_msgs.msg import Altitude
    from geometry_msgs.msg import TwistWithCovarianceStamped
except ImportError:  # pragma: no cover
    Image = Imu = Range = FluidPressure = CameraInfo = Altitude = None  # type: ignore
    TwistWithCovarianceStamped = None  # type: ignore

ALLOWED_IMAGE_ENCODINGS = frozenset({"mono8", "8UC1", "MONO8"})


def quaternion_usable(q, norm_tol: float = 1e-2) -> bool:
    if not all(math.isfinite(v) for v in (q.x, q.y, q.z, q.w)):
        return False
    n = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
    if not math.isfinite(n) or n < 1e-6:
        return False
    return abs(n - 1.0) <= norm_tol


def check_image(msg) -> Tuple[Optional[int], Optional[str]]:
    if not stamp_valid(msg.header.stamp):
        return None, "invalid header.stamp"
    enc = msg.encoding
    if enc not in ALLOWED_IMAGE_ENCODINGS and enc.lower() not in {"mono8", "8uc1"}:
        return stamp_to_ns(msg.header.stamp), f"unsupported encoding '{enc}'"
    if msg.width < 1 or msg.height < 1:
        return stamp_to_ns(msg.header.stamp), "invalid image dimensions"
    return stamp_to_ns(msg.header.stamp), None


def check_imu_attitude(msg) -> Tuple[Optional[int], Optional[str], bool]:
    if not stamp_valid(msg.header.stamp):
        return None, "invalid header.stamp", False
    cov0 = msg.orientation_covariance[0] if len(msg.orientation_covariance) else 0.0
    if cov0 < 0:  # sensor_msgs convention: -1 = unknown
        return stamp_to_ns(msg.header.stamp), "orientation unavailable (covariance=-1)", False
    if not quaternion_usable(msg.orientation):
        return stamp_to_ns(msg.header.stamp), "orientation quaternion unusable", False
    return stamp_to_ns(msg.header.stamp), None, True


def check_altitude(msg) -> Tuple[Optional[int], Optional[str]]:
    if not stamp_valid(msg.header.stamp):
        return None, "invalid header.stamp"
    if not math.isfinite(msg.relative):
        return stamp_to_ns(msg.header.stamp), "relative altitude non-finite"
    return stamp_to_ns(msg.header.stamp), None


def check_range(
    msg, assoc_min: Optional[float] = None, assoc_max: Optional[float] = None
) -> Tuple[Optional[int], Optional[str], Optional[str]]:
    """Returns (stamp_ns, fatal_err, warn_code)."""
    if not stamp_valid(msg.header.stamp):
        return None, "invalid header.stamp", None
    r = float(msg.range)
    if not math.isfinite(r):
        return stamp_to_ns(msg.header.stamp), "range non-finite", None
    if msg.min_range < msg.max_range:
        if r < msg.min_range or r > msg.max_range:
            return (
                stamp_to_ns(msg.header.stamp),
                "range outside sensor [min_range,max_range]",
                None,
            )
    warn = None
    if assoc_min is not None and assoc_max is not None:
        if not (assoc_min < r < assoc_max):
            warn = "RANGE_ASSOC_GATE"
    return stamp_to_ns(msg.header.stamp), None, warn


def check_body_velocity(msg) -> Tuple[Optional[int], Optional[str]]:
    if not stamp_valid(msg.header.stamp):
        return None, "invalid header.stamp"
    v = msg.twist.twist.linear
    if not all(math.isfinite(x) for x in (v.x, v.y, v.z)):
        return stamp_to_ns(msg.header.stamp), "linear velocity non-finite"
    return stamp_to_ns(msg.header.stamp), None


def check_camera_info(msg, image_path: str):
    intr, err = map_camera_info(msg, image_path)
    if err:
        stamp = stamp_to_ns(msg.header.stamp) if stamp_valid(msg.header.stamp) else None
        return stamp, err, None
    stamp = stamp_to_ns(msg.header.stamp) if stamp_valid(msg.header.stamp) else None
    if stamp is None:
        return None, "invalid header.stamp on CameraInfo", None
    return stamp, None, intr