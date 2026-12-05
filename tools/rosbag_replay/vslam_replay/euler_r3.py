"""Euler_to_Ra2b / Ra2b_to_Euler (column-major), matching production C++."""
from __future__ import annotations

import math
from typing import Tuple

import numpy as np


def euler_to_ra2b_col(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cp, sp, cy, sy = math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    cr, sr = math.cos(roll), math.sin(roll)
    r = np.zeros((3, 3))
    r[0, 0] = cy * cp
    r[1, 0] = -sy * cr + cy * sp * sr
    r[2, 0] = sy * sr + cy * sp * cr
    r[0, 1] = sy * cp
    r[1, 1] = cy * cr + sy * sp * sr
    r[2, 1] = -cy * sr + sy * sp * cr
    r[0, 2] = -sp
    r[1, 2] = cp * sr
    r[2, 2] = cp * cr
    return r


def rr2c_to_mono_euler_params(rr2c: np.ndarray, atol: float = 1e-9) -> Tuple[float, float, float]:
    """Euler triple that exactly reproduces Rr2c via Euler_to_Ra2b_colum_major (production)."""
    import math

    candidates = [
        (0.0, 0.0, -math.pi / 2),
        (0.0, 0.0, math.pi / 2),
        (math.pi, 0.0, -math.pi / 2),
        (math.pi, 0.0, math.pi / 2),
        (-math.pi, 0.0, -math.pi / 2),
        (-math.pi, 0.0, math.pi / 2),
    ]
    best: Tuple[float, float, float] | None = None
    best_err = float("inf")
    for roll, pitch, yaw in candidates:
        err = float(np.max(np.abs(euler_to_ra2b_col(roll, pitch, yaw) - rr2c)))
        if err < best_err:
            best_err = err
            best = (roll, pitch, yaw)
    if best is None or best_err > atol:
        raise ValueError(f"no Euler_to_Ra2b triple matches Rr2c within {atol} (best={best_err})")
    return best


def ra2b_to_euler_col(r: np.ndarray) -> Tuple[float, float, float]:
    r11, r21, r31 = r[0, 0], r[1, 0], r[2, 0]
    r12, r22, r32 = r[0, 1], r[1, 1], r[2, 1]
    r13, r23, r33 = r[0, 2], r[1, 2], r[2, 2]
    roll = math.atan2(-r23, r33)
    pitch = math.atan2(r13, math.sqrt(max(0.0, 1.0 - r13 * r13)))
    yaw = math.atan2(-r12, r11)
    return roll, pitch, yaw