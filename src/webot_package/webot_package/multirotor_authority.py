"""Validated horizontal limits for explicitly opted-in native experiments."""

from dataclasses import dataclass
from math import isfinite, radians, tan


@dataclass(frozen=True)
class HorizontalAuthority:
    tilt_deg: float = 12.0
    accel_mps2: float = 2.5

    def __post_init__(self):
        if not isfinite(self.tilt_deg) or not 0 < self.tilt_deg <= 30:
            raise ValueError("--max-tilt-deg must be greater than 0 and at most 30")
        if not isfinite(self.accel_mps2) or not 0 < self.accel_mps2 <= 5.5:
            raise ValueError("--max-horizontal-accel must be greater than 0 and at most 5.5")

    @property
    def tilt_rad(self):
        return radians(self.tilt_deg)

    def effective(self, gravity):
        return min(self.accel_mps2, gravity * tan(self.tilt_rad))
