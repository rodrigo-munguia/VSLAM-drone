"""CameraInfo mapping — mirrors localslam camera_calibration.hpp (Python)."""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

UNSUPPORTED_D_EPS = 1e-9


@dataclass
class Intrinsics:
    width: int
    height: int
    fc_u: float
    fc_v: float
    cc_u: float
    cc_v: float
    alpha_c: float
    distortions: List[float]
    optical_frame: str
    image_path: str


def nearly_equal(a: float, b: float, eps: float = 1e-9) -> bool:
    return abs(a - b) <= eps


def is_supported_distortion_model(model: str) -> bool:
    return model in ("", "plumb_bob", "plumb_bob_k3")


def map_camera_info(msg, image_path: str) -> Tuple[Optional[Intrinsics], Optional[str]]:
    if image_path not in ("raw", "rectified"):
        return None, "image_path must be 'raw' or 'rectified'"
    if msg.width < 1 or msg.height < 1:
        return None, "CameraInfo width/height must be >= 1"
    if (msg.binning_x not in (0, 1)) or (msg.binning_y not in (0, 1)):
        return None, "unsupported binning_x/y (only 0 or 1 allowed)"
    roi = msg.roi
    roi_full = (
        roi.x_offset == 0
        and roi.y_offset == 0
        and (
            (roi.width == 0 and roi.height == 0)
            or (roi.width == msg.width and roi.height == msg.height)
        )
    )
    if not roi_full:
        return None, "unsupported CameraInfo ROI (must be full-frame)"
    if not is_supported_distortion_model(msg.distortion_model):
        return (
            None,
            f"unsupported distortion_model='{msg.distortion_model}'",
        )

    intr = Intrinsics(
        width=int(msg.width),
        height=int(msg.height),
        fc_u=0.0,
        fc_v=0.0,
        cc_u=0.0,
        cc_v=0.0,
        alpha_c=0.0,
        distortions=[0.0] * 5,
        optical_frame=msg.header.frame_id or "",
        image_path=image_path,
    )

    if image_path == "raw":
        if len(msg.k) < 9:
            return None, "CameraInfo.K incomplete for raw path"
        fx, fy, cx, cy, skew = msg.k[0], msg.k[4], msg.k[2], msg.k[5], msg.k[1]
        if not all(math.isfinite(x) for x in (fx, fy, cx, cy, skew)) or fx == 0 or fy == 0:
            return None, "invalid/uncalibrated K for raw path"
        intr.fc_u, intr.fc_v, intr.cc_u, intr.cc_v = fx, fy, cx, cy
        intr.alpha_c = skew / fy if fy != 0 else 0.0
        d = list(msg.d)
        while len(d) < 5:
            d.append(0.0)
        if len(d) > 5:
            for i in range(5, len(d)):
                if not nearly_equal(d[i], 0.0):
                    return None, "unsupported CameraInfo.D length/coeffs beyond k1..k3"
        k1, k2, p1, p2, k3 = d[0], d[1], d[2], d[3], d[4]
        if not all(math.isfinite(x) for x in (k1, k2, p1, p2, k3)):
            return None, "non-finite CameraInfo.D"
        if (
            not nearly_equal(p1, 0.0)
            or not nearly_equal(p2, 0.0)
            or not nearly_equal(k3, 0.0)
        ):
            return (
                None,
                "tangential/k3 distortion not applied by estimator (p1,p2,k3 must be ~0)",
            )
        intr.distortions = [k1, k2, 0.0, 0.0, 0.0]
    else:
        if len(msg.p) < 12:
            return None, "CameraInfo.P incomplete for rectified path"
        fx, fy, cx, cy, skew = msg.p[0], msg.p[5], msg.p[2], msg.p[6], msg.p[1]
        if not all(math.isfinite(x) for x in (fx, fy, cx, cy, skew)) or fx == 0 or fy == 0:
            return None, "invalid P for rectified path"
        intr.fc_u, intr.fc_v, intr.cc_u, intr.cc_v = fx, fy, cx, cy
        intr.alpha_c = skew / fy if fy != 0 else 0.0
        d = list(msg.d)
        for coeff in d:
            if not nearly_equal(coeff, 0.0):
                return None, "rectified path requires zero distortion coefficients in D"
        intr.distortions = [0.0] * 5

    return intr, None


def intrinsics_equal(a: Intrinsics, b: Intrinsics, eps: float = 1e-6) -> bool:
    if a.width != b.width or a.height != b.height or a.image_path != b.image_path:
        return False
    for attr in ("fc_u", "fc_v", "cc_u", "cc_v", "alpha_c"):
        if abs(getattr(a, attr) - getattr(b, attr)) > eps:
            return False
    for i in range(5):
        if abs(a.distortions[i] - b.distortions[i]) > eps:
            return False
    return True