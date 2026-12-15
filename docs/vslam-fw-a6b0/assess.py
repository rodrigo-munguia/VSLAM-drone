"""Measure cruise clearance and epoch-registered estimation error."""

import argparse
from bisect import bisect_left
from collections import Counter
import csv
import json
from math import dist, hypot, sqrt
from pathlib import Path
import re
from statistics import mean


def rows(path):
    with path.open() as stream:
        yield from map(json.loads, stream)


def limits(values):
    return [min(values), max(values)]


def clearance(recording, enable):
    records = rows(recording)
    meta = next(records)
    world = Path(meta["environment"]).read_text()
    grid = re.search(r'ElevationGrid\s*\{(.*?)height\s*\[([^\]]+)\]', world, re.S)
    terrain = list(map(float, grid[2].replace(",", " ").split()))
    origin = tuple(map(float, re.search(r'translation (-500 -500 0)', world)[1].split()))
    width = int(re.search(r'xDimension\s+(\d+)', grid[1])[1])
    spacing = float(re.search(r'xSpacing\s+([\d.]+)', grid[1])[1])

    def bounds(position):
        x, y, z = position
        col, row = int((x-origin[0])/spacing), int((y-origin[1])/spacing)
        assert 0 <= row < width-1 and 0 <= col < width-1
        heights = [terrain[(row+j)*width+col+i]+origin[2] for i in (0,1) for j in (0,1)]
        return z-max(heights), z-min(heights)

    aircraft, payload, airspeed, ground_speed, laser = [], [], [], [], []
    preparation = Counter()
    for row in records:
        if row["record"] != "mission_tick":
            continue
        t = row["webots_time_s"]
        committed = row["payload"]["actual"]
        if t < enable:
            for sensor in ("camera", "ahrs", "laser"):
                item = row.get("sensors", {}).get(sensor)
                if item and item["valid"]:
                    preparation[sensor] += 1
        aircraft.append(bounds(row["webots_position"]))
        payload.append(bounds(committed["ahrs"]["position_m"]))
        airspeed.append(row["model"]["state"]["airspeed"])
        ground_speed.append(hypot(*row["model"]["ground_velocity"][:2]))
        sample = row.get("sensors", {}).get("laser")
        if sample and sample["valid"]:
            laser.append(sample["range_m"])

    return {"aircraft_agl_grid_envelope_m": [min(p[0] for p in aircraft),max(p[1] for p in aircraft)],
            "ahrs_agl_grid_envelope_m": [min(p[0] for p in payload),max(p[1] for p in payload)],
            "airspeed_mps": limits(airspeed), "ground_speed_mps": limits(ground_speed),
            "laser_slant_m": limits(laser), "valid_pre_enable": dict(preparation)}


def assess(events):
    data = list(rows(events))
    truth = {row["k"]: row["xyz"] for row in data if row["kind"] == "aligned"}
    ticks = sorted(truth)
    images = {row["k"] for row in data if row["kind"] == "image"}
    tracks = [row for row in data if row["kind"] == "tracks"]
    results = {"topics": dict(Counter(r["kind"] for r in data)),
               "references": [r for r in data if r["kind"] in ("reference", "enable")],
               "exact_track_image_stamps": sum(r["k"] in images for r in tracks),
               "peak_matched_features": max((r["features"] for r in tracks), default=0),
               "peak_matched_anchors": max((r["anchors"] for r in tracks), default=0)}
    profile = events.with_name("visual.csv")
    if profile.is_file():
        with profile.open() as stream:
            frames = list(csv.DictReader(stream))
        results.update(visual_updates_accepted=sum(int(r["accepted"]) for r in frames),
                       visual_frames=len(frames),
                       peak_tracked_features=max((int(r["n_feats"]) for r in frames),default=0),
                       peak_active_anchors=max((int(r["n_anchors"]) for r in frames),default=0))
    pairs = []
    for row in data:
        if row["kind"] != "odom":
            continue
        k = row["k"]
        i = bisect_left(ticks, k)
        if not 0 < i < len(ticks):
            continue
        left, right = ticks[i-1:i+1]
        weight = (k-left)/(right-left)
        expected = [a+(b-a)*weight for a,b in zip(truth[left],truth[right])]
        pairs.append((row,expected,[a-b for a,b in zip(row["xyz"],expected)]))
    if not pairs:
        return results

    actual0, actual1 = pairs[0][1], pairs[-1][1]
    travel = sum(dist(a[1],b[1]) for a,b in zip(pairs,pairs[1:]))
    estimated_travel = sum(dist(a[0]["xyz"],b[0]["xyz"]) for a,b in zip(pairs,pairs[1:]))
    duration = (pairs[-1][0]["k"]-pairs[0][0]["k"])/1e9
    dx,dy = (actual1[i]-actual0[i] for i in (0,1))
    heading_length = hypot(dx,dy)
    along, cross = [], []
    if heading_length:
        for row,_,(ex,ey,_) in pairs:
            along.append((row["k"]/1e9,(ex*dx+ey*dy)/heading_length))
            cross.append((-ex*dy+ey*dx)/heading_length)
    errors = [p[2] for p in pairs]
    end = hypot(*errors[-1])
    results.update(window_s=[pairs[0][0]["k"]/1e9,pairs[-1][0]["k"]/1e9],
                   duration_s=duration, samples=len(pairs), truth_distance_m=travel,
                   estimate_distance_m=estimated_travel,
                   horizontal_rmse_m=sqrt(mean(x*x+y*y for x,y,_ in errors)),
                   vertical_rmse_m=sqrt(mean(z*z for _,_,z in errors)),
                   rmse_m=sqrt(mean(sum(v*v for v in e) for e in errors)),
                   endpoint_error_m=end, endpoint_normalized=end/travel if travel else None,
                   along_track_error_m=along[::25]+along[-1:],
                   cross_track_endpoint_error_m=cross[-1] if cross else None,
                   actual_mean_payload_speed_mps=travel/duration,
                   initial_estimate_body_velocity_mps=pairs[0][0].get("body_velocity"),
                   final_estimate_body_velocity_mps=pairs[-1][0].get("body_velocity"))
    return results


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("replays", type=Path, nargs="*")
    args = parser.parse_args()
    report = {"cruise": clearance(args.capture, 3),
              "replays": {path.name: assess(path/"events.jsonl") for path in args.replays}}
    print(json.dumps(report,indent=2))
