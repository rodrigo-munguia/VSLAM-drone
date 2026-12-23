"""Independent seeded Gaussian common navigation position measurement."""

from hashlib import sha256
from random import Random

from .slam_payload import finite_scalar, finite_vector


def _stream(seed, role):
    return Random(int.from_bytes(sha256(f"slam-nav-v1:{seed}:{role}".encode()).digest(), "big"))


class NavigationErrors:
    """One private process per recording. Call only for committed scheduled slots.

    Horizontal and vertical errors use separate random streams, drawn at a single
    acquisition epoch. No state is shared with the IMU error process.
    """

    def __init__(self, seed, sigma_xy_m, sigma_z_m):
        self.seed = seed
        self.sigma_xy_m = finite_scalar(sigma_xy_m, "navigation sigma_xy_m")
        self.sigma_z_m = finite_scalar(sigma_z_m, "navigation sigma_z_m")
        if self.sigma_xy_m < 0 or self.sigma_z_m < 0:
            raise ValueError("navigation sigmas must be nonnegative")
        self.streams = {"xy": _stream(seed, "xy"), "z": _stream(seed, "z")}
        self.time_s = 0.0

    def acquire(self, time_s, reference_xyz):
        """Return the noisy position and its truth record for one acquisition epoch."""
        time_s = finite_scalar(time_s, "navigation acquisition time")
        if time_s <= self.time_s:
            raise ValueError("navigation acquisition time must increase")
        reference = finite_vector(reference_xyz, 3, "navigation reference")
        xy = self.streams["xy"]
        error = (xy.gauss(0, self.sigma_xy_m), xy.gauss(0, self.sigma_xy_m),
                 self.streams["z"].gauss(0, self.sigma_z_m))
        measured = tuple(r + e for r, e in zip(reference, error))
        self.time_s = time_s
        return measured, {"reference_m": reference, "error_m": error}
