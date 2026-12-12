#!/usr/bin/env python3
"""Check FW-A2a Webots JSONL traces and print numerical evidence."""

import argparse
from hashlib import sha256
import json
from math import atan2, degrees, dist, hypot
from pathlib import Path


STEP = 0.008
DURATIONS = {"east": 10, "north": 10, "left": 8, "right": 8, "transitions": 14, "speed": 20}


def _require(condition, message):
    if not condition:
        raise ValueError(message)


def _geodesic(left, right):
    # Frobenius distance gives the relative angle for two proper rotations.
    from math import asin
    return 2 * asin(min(1.0, dist(left, right) / (2 * 2 ** 0.5)))


def _heading(row):
    matrix = row["webots_orientation"]
    return atan2(matrix[3], matrix[0])


def _pitch(row):
    matrix = row["webots_orientation"]
    return atan2(matrix[6], hypot(matrix[0], matrix[3]))


def _inspect(path, fixture):
    with path.open() as stream:
        rows = [json.loads(line) for line in stream]
    _require(len(rows) == round(DURATIONS[fixture] / STEP) + 1, f"{fixture}: wrong tick count")
    poses = [row["webots_position"] for row in rows]
    orientations = [row["webots_orientation"] for row in rows]
    model_positions = [row["model"]["state"]["position"] for row in rows]
    errors = {"position_m": 0.0, "field_m": 0.0, "orientation_rad": 0.0, "clock_s": 0.0}
    for tick, row in enumerate(rows):
        _require(row["tick"] == tick, f"{fixture}: duplicate or missing tick {tick}")
        expected = [value for matrix_row in row["model"]["orientation"] for value in matrix_row]
        errors["position_m"] = max(errors["position_m"], dist(poses[tick], model_positions[tick]))
        errors["field_m"] = max(errors["field_m"], dist(row["applied_position"], model_positions[tick]))
        errors["orientation_rad"] = max(errors["orientation_rad"], _geodesic(expected, orientations[tick]))
        errors["clock_s"] = max(errors["clock_s"], abs(row["webots_time_s"] - tick * STEP),
                                abs(row["webots_time_s"] - row["model"]["state"]["time_s"]))
    _require(max(errors[key] for key in ("position_m", "field_m", "orientation_rad")) <= 1e-5,
             f"{fixture}: same-tick pose error {errors}")
    _require(errors["clock_s"] <= 1e-8, f"{fixture}: simulation clock error {errors}")
    lag_error = min(dist(current, previous) for current, previous in zip(poses[1:], model_positions))
    max_step = max(dist(a, b) for a, b in zip(poses, poses[1:]))
    max_rotation = max(_geodesic(a, b) for a, b in zip(orientations, orientations[1:]))
    forward_speed = []
    for pose, later, matrix in zip(poses, poses[1:], orientations):
        delta = [b - a for a, b in zip(pose, later)]
        forward_speed.append(sum(d * matrix[i] for i, d in zip((0, 3, 6), delta)) / STEP)
    _require(min(forward_speed) > 9.0 and max_step <= 25 * STEP + 1e-6,
             f"{fixture}: forward-motion continuity failed")
    _require(max_rotation < 0.02, f"{fixture}: rotation discontinuity")
    _require(lag_error > 0.07, f"{fixture}: one-tick offset not distinguishable")
    _require(all(abs(value) < 246 for position in poses for value in position[:2]),
             f"{fixture}: outside the 500 m footprint with airframe allowance")
    _require(min(position[2] for position in poses) > 26, f"{fixture}: low for the frozen scene")

    if fixture in ("east", "north"):
        axis = 0 if fixture == "east" else 1
        expected = [0, 0, 0]
        expected[axis] = 150
        delta = [b - a for a, b in zip(poses[0], poses[-1])]
        _require(dist(delta, expected) < 1e-5, f"{fixture}: cardinal translation {delta}")
        _require(orientations[0][axis * 3] > 0.99 and _pitch(rows[0]) > 0,
                 f"{fixture}: forward axis or trim pitch incorrect")
    if fixture in ("left", "right"):
        sign = 1 if fixture == "left" else -1
        # R[2,1] is the altitude component of the green/left wing axis.
        _require(all(sign * matrix[7] < -0.4 for matrix in orientations),
                 f"{fixture}: incorrect wing-down sign")
        _require(sign * _heading(rows[-1]) > 2.4, f"{fixture}: incorrect turn direction")
    if fixture == "transitions":
        climb, descent = rows[375], rows[1000]
        _require(climb["webots_orientation"][7] > 0.4 and descent["webots_orientation"][7] < -0.4,
                 "transitions: expected positive then negative bank")
        _require(climb["webots_position"][2] > 58 and descent["webots_position"][2] < 57,
                 "transitions: expected climb followed by descent")
        _require(_pitch(climb) > 0 and _pitch(descent) < 0, "transitions: incorrect pitch signs")
        _require(abs(orientations[-1][7]) < 0.002, "transitions: did not roll out")
    if fixture == "speed":
        _require(abs(dist(*poses[:2]) / STEP - 10) < 0.01
                 and abs(dist(*poses[-2:]) / STEP - 25) < 0.1,
                 "speed: read-back displacement does not span the intended cruise range")
    print(f"{path.stem}: {len(rows)} rows, {errors}, min stale-position error={lag_error:.9g} m")
    print(f"  final ENU={poses[-1]}, heading={degrees(_heading(rows[-1])):.6f} deg, "
          f"altitude={min(p[2] for p in poses):.6f}..{max(p[2] for p in poses):.6f} m, "
          f"max adjacent rotation={max_rotation:.9g} rad, max displacement={max_step:.9g} m")
    if fixture == "transitions":
        print(f"  3 s/8 s pitch: {degrees(_pitch(climb)):.6f}/{degrees(_pitch(descent)):.6f} deg")
    if fixture == "speed":
        print(f"  start/end interval speeds: {dist(*poses[:2]) / STEP:.9f}/"
              f"{dist(*poses[-2:]) / STEP:.9f} m/s")


def main():
    """Validate six fixture files, a transition replay and alternate environment."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    root = parser.parse_args().directory
    for fixture in DURATIONS:
        _inspect(root / f"{fixture}.jsonl", fixture)
    for primary, alternate in (("transitions", "transitions-replay"), ("east", "alternate")):
        raw = (root / f"{primary}.jsonl").read_bytes()
        _require(raw == (root / f"{alternate}.jsonl").read_bytes(),
                 f"{primary} and {alternate}: trace differs")
        print(f"{primary}/{alternate}: byte-identical, sha256={sha256(raw).hexdigest()}")


if __name__ == "__main__":
    main()
