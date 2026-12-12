#!/usr/bin/env python3
"""Deterministic Zaca Webots terrain vs source heightfield (VSLAM-XENV-A2)."""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
ZACA = ROOT / "src" / "webot_package" / "worlds" / "zaca"
sys.path.insert(0, str(ZACA))
from build_zaca_webots_world import z_at_terrain_enu  # noqa: E402


def parse_wbt_grid(path: Path):
    text = path.read_text()
    for which in ("geometry", "boundingObject"):
        m = re.search(
            rf"{which} ElevationGrid \{{\s*xDimension (\d+)\s*xSpacing ([\d.]+)\s*"
            r"yDimension (\d+)\s*ySpacing ([\d.]+)\s*height \[([^\]]+)\]",
            text,
            re.S,
        )
        if not m:
            raise SystemExit(f"{which} ElevationGrid not found")
        xd, xs, yd, ys = int(m.group(1)), float(m.group(2)), int(m.group(3)), float(m.group(4))
        h = np.array([float(x) for x in re.findall(r"-?\d+\.\d+", m.group(5))])
        yield which, xd, xs, yd, ys, h


def grid_z_webots(
    h: np.ndarray, xd: int, yd: int, sw_x: float, sw_y: float, xs: float, ys: float, wx: float, wy: float
) -> float:
    """Bilinear sample Webots ElevationGrid at horizontal (wx, wy)."""
    ix = (wx - sw_x) / xs
    iy = (wy - sw_y) / ys
    ix = max(0.0, min(ix, xd - 1))
    iy = max(0.0, min(iy, yd - 1))
    i0 = min(int(math.floor(ix)), xd - 2)
    j0 = min(int(math.floor(iy)), yd - 2)
    fx, fy = ix - i0, iy - j0
    H = h.reshape(yd, xd)

    def v(j, i):
        return H[j, i]

    return float(
        v(j0, i0) * (1 - fx) * (1 - fy)
        + v(j0, i0 + 1) * fx * (1 - fy)
        + v(j0 + 1, i0) * (1 - fx) * fy
        + v(j0 + 1, i0 + 1) * fx * fy
    )


def benchmark_waypoints() -> list[tuple[str, float, float]]:
    """Home-relative east/north from benchmark YAML anchors (entrance = home)."""
    b1 = [
        ("B1 transit", -255.0, -125.0),
        ("B1 corner", -105.0, -25.0),
    ]
    t3 = [("T3 anchor", -350.0, 100.0)]
    t6 = [("T6 seed", -300.0, 75.0)]
    t7 = [("T7 seed", -350.0, 130.0)]
    t8 = [("T8 seed", -375.0, 180.0)]
    return b1 + t3 + t6 + t7 + t8


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--json-out", type=Path, default=None)
    args = ap.parse_args()

    manifest = json.loads((ZACA / "zaca_terrain.json").read_text())
    field = json.loads((ZACA / "zaca_heightfield.json").read_text())
    meta = json.loads((ZACA / "world_generation_meta.json").read_text())
    wbt = ZACA / "zaca_aerial.wbt"

    rows, cols = int(field["rows"]), int(field["cols"])
    width_m, height_m = float(field["width_m"]), float(field["height_m"])
    z_flat = [float(v) for v in field["z_rel"]]
    ent_e, ent_n = manifest["entrance"]["local_xy_m"]
    ent_e, ent_n = float(ent_e), float(ent_n)
    ent_z = float(manifest["entrance"]["terrain_z_rel_m"])

    grids = list(parse_wbt_grid(wbt))
    geom = grids[0]
    bo = grids[1]
    _, xd_g, xs_g, yd_g, ys_g, h_g = geom
    _, xd_b, xs_b, yd_b, ys_b, h_b = bo
    assert (xd_g, xs_g, yd_g, ys_g) == (xd_b, xs_b, yd_b, ys_b)
    assert np.max(np.abs(h_g - h_b)) < 1e-9, "geometry vs boundingObject heights differ"
    xd, xs, yd, ys, h = xd_g, xs_g, yd_g, ys_g, h_g
    assert xd == cols and yd == rows
    sw_x, sw_y, _ = meta["sw_translation_m"]

    src_min, src_max = min(z_flat), max(z_flat)
    results = {
        "extent_m": [width_m, height_m],
        "grid": [cols, rows],
        "spacing_m": [xs, ys],
        "sw_translation_m": [sw_x, sw_y],
        "z_rel_source_min_max_m": [src_min, src_max],
        "entrance_terrain_z_rel_m": ent_z,
        "samples": [],
        "max_abs_interpolation_delta_m": 0.0,
    }

    def add_sample(name: str, wx: float, wy: float):
        te, tn = wx + ent_e, wy + ent_n
        z_src = z_at_terrain_enu(z_flat, rows, cols, width_m, height_m, te, tn)
        z_wb = grid_z_webots(h, xd, yd, sw_x, sw_y, xs, ys, wx, wy)
        delta = z_wb - z_src
        results["samples"].append(
            {
                "name": name,
                "webots_en_m": [wx, wy],
                "terrain_en_m": [te, tn],
                "z_source_m": z_src,
                "z_webots_grid_m": z_wb,
                "delta_m": delta,
            }
        )
        results["max_abs_interpolation_delta_m"] = max(
            results["max_abs_interpolation_delta_m"], abs(delta)
        )

    add_sample("entrance", 0.0, 0.0)
    add_sample("terrain_centre", -ent_e, -ent_n)
    add_sample("sw_corner", -width_m / 2 - ent_e, -height_m / 2 - ent_n)
    add_sample("ne_corner", width_m / 2 - ent_e, height_m / 2 - ent_n)

    west, south, east, north = manifest["bbox_wgs84"]
    lon_c, lat_c = manifest["center_wgs84"]
    # bbox corners in terrain ENU (equirectangular, same as build_zaca_terrain)
    R = 6_378_137.0

    def ll_to_enu(lon, lat):
        x = (lon - lon_c) * R * math.cos(math.radians(lat_c)) * math.pi / 180.0
        y = (lat - lat_c) * R * math.pi / 180.0
        return x, y

    for label, lon, lat in [
        ("bbox_sw", west, south),
        ("bbox_ne", east, north),
    ]:
        te, tn = ll_to_enu(lon, lat)
        add_sample(label, te - ent_e, tn - ent_n)

    for name, e, n in benchmark_waypoints():
        add_sample(name, e, n)

    # Texture registration: centre pixel should map near terrain centre
    S = 3072
    u, v = 0.5, 0.5
    tex_e = (u - 0.5) * width_m
    tex_n = (0.5 - v) * height_m
    add_sample("texture_centre_uv_0.5", tex_e - ent_e, tex_n - ent_n)

    # Downward range (geometric): body at (wx, wy, z_uav), laser aligned -Z, ignore noise.
    spawn_z = float(meta["spawn_m"][2])
    cruise_z = spawn_z + (50.0 - (spawn_z - ent_z))  # home-relative cmd 50 m ≈ +50 above hover ref
    hover_agl = spawn_z - z_at_terrain_enu(z_flat, rows, cols, width_m, height_m, ent_e, ent_n)
    for label, wx, wy, z_uav in [
        ("range_at_spawn_hover", 0.0, 0.0, spawn_z),
        ("range_40m_east_50m_cmd", 40.0, 0.0, ent_z + 50.0),
    ]:
        z_gnd = z_at_terrain_enu(
            z_flat, rows, cols, width_m, height_m, wx + ent_e, wy + ent_n
        )
        vert_clear = z_uav - z_gnd
        results.setdefault("range_geometry", []).append(
            {
                "name": label,
                "webots_xy_m": [wx, wy],
                "z_uav_m": z_uav,
                "z_terrain_m": z_gnd,
                "vertical_clearance_m": vert_clear,
                "note": "Webots ds_tfa300l ray length ≈ vertical clearance if nadir (body-level approx)",
            }
        )

    results["spawn_hover_agl_m"] = hover_agl

    ok = results["max_abs_interpolation_delta_m"] < 0.05
    results["verdict"] = "PASS" if ok else "FAIL"

    text = json.dumps(results, indent=2)
    print(text)
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(text + "\n")
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()