"""Audited environment settings for the native multirotor launchers."""

from dataclasses import dataclass
import json
from math import ceil, floor, isclose, isfinite
from pathlib import Path
import re

PROJECT = Path(__file__).resolve().parents[1]
WORLDS = PROJECT / "worlds"
CONFIG = PROJECT / "resource" / "mission_environments"
REGISTERED = {
    "earth_aerial.wbt": "earth",
    "zaca/zaca_aerial.wbt": "zaca",
    "vmt_benchmark/vmt_oval.wbt": "vmt_benchmark",
}


@dataclass(frozen=True)
class Site:
    version: int
    world: str
    registration: str
    axes: str
    altitude: str
    step_ms: int
    footprint_m: tuple[float, float, float, float]
    margin_m: float
    cruise_z_m: tuple[float, float]
    spawn_m: tuple[float, float, float]
    pad_xy_m: tuple[float, float]
    pad_surface_z_m: float
    touchdown_z_m: float

    def contains(self, xy):
        x0, y0, x1, y1 = self.footprint_m
        m = self.margin_m
        return x0 + m <= xy[0] <= x1 - m and y0 + m <= xy[1] <= y1 - m


def load_site(world):
    try:
        data = json.loads((CONFIG / f"{REGISTERED[world]}.json").read_text())
        for key, size in (("footprint_m", 4), ("cruise_z_m", 2), ("spawn_m", 3), ("pad_xy_m", 2)):
            value = data[key]
            if not isinstance(value, list) or len(value) != size:
                raise ValueError(f"invalid {key}")
            data[key] = tuple(value)
        site = Site(**data)
        numbers = (*site.footprint_m, *site.cruise_z_m, *site.spawn_m, *site.pad_xy_m,
                   site.margin_m, site.pad_surface_z_m, site.touchdown_z_m)
        if any(type(v) not in (int, float) or not isfinite(v) for v in numbers):
            raise ValueError("expected finite site coordinates")
        if (type(site.version) is not int or site.version != 1 or site.world != world
                or not isinstance(site.registration, str) or not site.registration
                or site.axes != "ENU" or site.altitude != "world_up"
                or type(site.step_ms) is not int or site.step_ms != 8
                or site.margin_m < 25 or not site.contains(site.pad_xy_m)
                or site.spawn_m[:2] != site.pad_xy_m
                or not isclose(site.touchdown_z_m - site.pad_surface_z_m, .07, abs_tol=.002)
                or not site.touchdown_z_m < site.spawn_m[2] < site.cruise_z_m[0] < site.cruise_z_m[1]):
            raise ValueError("inconsistent registration, footprint, pad, spawn or timestep")
        return site
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError(f"invalid registered environment metadata for {world}: {error}") from error


EARTH_SITE = load_site("earth_aerial.wbt")


def resolve_site(selection):
    path = Path(selection)
    if not path.is_absolute():
        # Use only the exact registered relative spelling or the canonical absolute path.
        if selection not in REGISTERED:
            raise ValueError("native multirotor supports only the audited registered environments")
        path = WORLDS / path
    for world in REGISTERED:
        expected = (WORLDS / world).resolve()
        if path.resolve() == expected:
            site = load_site(world)
            verify_world(expected, site)
            return expected, site
    raise ValueError("native multirotor supports only the audited registered environments")


def verify_world(path, site):
    source = path.read_text()
    world_info = re.search(r"(?ms)^WorldInfo \{([^}]+)", source)
    body = re.search(r'(?ms)^Mavic2Pro \{\s*translation\s+([^\n]+)\s+name "webot_robot"', source)
    if (not world_info or not re.search(r'coordinateSystem\s+"ENU"', world_info[1])
            or not re.search(rf"basicTimeStep\s+{site.step_ms}\b", world_info[1])
            or not body or tuple(map(float, body[1].split())) != site.spawn_m
            or source.count('controller "<extern>"') != 1):
        raise ValueError("registered world does not match the audited ENU, timestep or Mavic spawn")
    if site.world == "zaca/zaca_aerial.wbt":
        verify_zaca_collision(source, site)


def verify_zaca_collision(source, site):
    """Verify the fixed Zaca pad and cruise envelope against the baked collision grid."""
    origin = re.search(r"DEF TERRAIN Solid \{\s*translation\s+([^\n]+)", source)
    grid = re.search(r"boundingObject ElevationGrid \{\s*xDimension (\d+)\s*xSpacing ([\d.]+)"
                     r"\s*yDimension (\d+)\s*ySpacing ([\d.]+)\s*height \[([^\]]+)\]", source)
    if not origin or not grid:
        raise ValueError("missing registered Zaca collision grid")
    sx, sy, sz = map(float, origin[1].split())
    nx, dx, ny, dy = int(grid[1]), float(grid[2]), int(grid[3]), float(grid[4])
    heights = tuple(map(float, grid[5].replace(",", " ").split()))
    if len(heights) != nx * ny or dx <= 0 or dy <= 0 or sz != 0:
        raise ValueError("invalid registered Zaca collision grid")
    x0, y0, x1, y1 = site.footprint_m
    i0, i1 = floor((x0 - sx) / dx), ceil((x1 - sx) / dx)
    j0, j1 = floor((y0 - sy) / dy), ceil((y1 - sy) / dy)
    if not (0 <= i0 < i1 < nx and 0 <= j0 < j1 < ny):
        raise ValueError("Zaca footprint extends outside the collision grid")
    peak = max(heights[j * nx + i] for j in range(j0, j1 + 1) for i in range(i0, i1 + 1))
    if site.cruise_z_m[0] - peak < 15:
        raise ValueError("Zaca cruise envelope lacks 15 m clearance above the registered footprint")
    x, y = site.pad_xy_m
    u, v = (x - sx) / dx, (y - sy) / dy
    i, j = floor(u), floor(v)
    u, v = u - i, v - j
    a, b = heights[j * nx + i], heights[j * nx + i + 1]
    c, d = heights[(j + 1) * nx + i], heights[(j + 1) * nx + i + 1]
    # The simulator splits the cell from southwest to northeast.
    pad_z = (1 - u) * a + (u - v) * b + v * d if u >= v else (1 - v) * a + (v - u) * c + u * d
    if not isclose(pad_z, site.pad_surface_z_m, abs_tol=.003):
        raise ValueError("Zaca pad datum does not match the collision triangle")
