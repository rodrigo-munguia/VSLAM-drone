"""Independent FW-A3b constant horizontal ENU disturbance inputs."""

from dataclasses import dataclass
from math import atan2, hypot, isfinite, sqrt
from pathlib import Path
import json
import re

CONFIGURATIONS = Path(__file__).resolve().parents[1] / "resource" / "disturbances"
PROGRESS_FLOOR_MPS = 0.05


@dataclass(frozen=True)
class ConstantWind:
    enu_mps: tuple = (0.0, 0.0, 0.0)

    def __post_init__(self):
        vector = self.enu_mps
        if (not isinstance(vector, (tuple, list)) or len(vector) != 3
                or any(type(value) not in (int, float) or not isfinite(value) for value in vector)):
            raise ValueError("mean_wind_enu_mps must contain three finite ENU components")
        if vector[2] != 0:
            raise ValueError("FW-A3b does not support nonzero vertical wind")
        if not isfinite(hypot(*vector)):
            raise ValueError("horizontal wind magnitude must be finite")
        object.__setattr__(self, "enu_mps", tuple(vector))

    @property
    def speed(self):
        return hypot(*self.enu_mps)

    def ground_velocity(self, air_velocity):
        if self.enu_mps == (0, 0, 0):
            return air_velocity
        east, north, up = air_velocity
        return east + self.enu_mps[0], north + self.enu_mps[1], up


CALM = ConstantWind()


def disturbance_path(value):
    path = Path(value)
    if re.fullmatch(r"[a-z][a-z0-9-]*", value):
        path = CONFIGURATIONS / f"{value}.json"
    return path.resolve()


def parse_disturbance(data):
    payload = json.loads(data)
    if (not isinstance(payload, dict) or set(payload) != {"version", "id", "mean_wind_enu_mps"}
            or type(payload["version"]) is not int or payload["version"] != 1
            or not isinstance(payload["id"], str) or not re.fullmatch(r"[a-z][a-z0-9-]*", payload["id"])):
        raise ValueError("disturbance must declare version 1, an id, and mean_wind_enu_mps only")
    return payload["id"], ConstantWind(payload["mean_wind_enu_mps"])


@dataclass(frozen=True)
class WindTriangle:
    ground_speed_mps: float
    air_course_rad: float
    crab_rad: float
    air_forward_mps: float


def wind_triangle(wind, horizontal_airspeed, tangent):
    """Invert a directed horizontal track on the positive air-tangent branch."""
    x, y = tangent
    east, north, _ = wind.enu_mps
    along = east*x + north*y
    cross = -east*y + north*x
    if abs(cross) >= horizontal_airspeed:
        raise ValueError("wind_triangle_infeasible: crosswind equals or exceeds horizontal airspeed")
    forward = sqrt((horizontal_airspeed-abs(cross)) * (horizontal_airspeed+abs(cross)))
    if forward <= PROGRESS_FLOOR_MPS:
        raise ValueError("wind_triangle_infeasible: air-tangent component is near zero")
    ground = along+forward
    if ground <= PROGRESS_FLOOR_MPS:
        raise ValueError("wind_ground_progress: forward ground speed is near zero or negative")
    crab = atan2(-cross, forward)
    return WindTriangle(ground, atan2(y, x)+crab, crab, forward)
