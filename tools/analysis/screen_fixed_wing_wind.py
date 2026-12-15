#!/usr/bin/env python3
"""Steady analytical down-selection only. Does not propagate an aircraft."""
import argparse
import csv
import math as m
from pathlib import Path

from validate_mission_a4a import plot

# Audited FW-A1/FW mission defaults. Kept explicit so this study cannot
# change the production state or inadvertently adopt new envelope settings.
G = 9.80665
STALL = 8.0
MARGIN = 1.2
BANK = 35.0
RESERVE = 2.0
SPEEDS = (10, 15, 20, 25)
WINDS = (0, 2, 4, 6)


def triangle(horizontal_air, along, cross):
    if abs(cross) >= horizontal_air:
        raise ValueError("no nonsingular forward-air branch")
    forward = m.sqrt((horizontal_air - abs(cross)) * (horizontal_air + abs(cross)))
    ground = along + forward
    if ground <= 0:
        raise ValueError("no positive ground progress")
    return ground, m.atan2(-cross, forward), forward


def turn(speed, radius, along, cross):
    ground, crab, forward = triangle(speed, along, cross)
    air_rate = ground * ground / (radius * forward)
    bank = -m.atan(speed * air_rate / G)  # CCW, FW-A1 sign
    load = 1 / m.cos(bank)
    return ground, crab, air_rate, bank, load


def write_csv(path, fields, rows):
    with path.open("w", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(fields.split(","))
        writer.writerows([[round(v, 8) if isinstance(v, float) else v for v in row] for row in rows])


def study(out):
    out.mkdir(parents=True, exist_ok=True)
    straight, orbits = [], []
    for speed in SPEEDS:
        for wind in WINDS:
            d = wind / m.sqrt(2)
            for name, along, cross in (("head", -wind, 0), ("tail", wind, 0), ("cross_left", 0, wind),
                                       ("oblique_head_left", -d, d), ("oblique_tail_left", d, d)):
                ground, crab, _ = triangle(speed, along, cross)
                straight.append((speed, wind, name, along, cross, ground, m.degrees(crab), speed / STALL))
            for radius in (65, 160):
                lo, hi = [turn(speed, radius, sign * wind, 0) for sign in (-1, 1)]
                maximum_bank = abs(m.degrees(hi[3]))
                protected = speed / (STALL * m.sqrt(hi[4]))
                limit = min(BANK, m.degrees(m.acos((STALL*MARGIN/speed)**2)))
                remaining = limit - maximum_bank
                rating = ("infeasible" if remaining < 0 else "fails_reserve" if remaining < RESERVE
                          else "near" if remaining < RESERVE + 3 else "steady_pass")
                points = [turn(speed, radius, wind*m.cos(i*m.tau/3600),
                               -wind*m.sin(i*m.tau/3600)) for i in range(3600)]
                assert abs(max(abs(p[3]) for p in points) - abs(hi[3])) < 1e-12
                slew = max(abs(m.degrees(points[(i+1)%3600][3] - points[i-1][3]))
                           / (2*m.tau/3600) * (p[0]/radius) for i, p in enumerate(points))
                orbits.append((speed, wind, radius, lo[0], hi[0], m.degrees(m.asin(wind/speed)),
                               m.degrees(lo[2]), m.degrees(hi[2]), m.degrees(hi[3]),
                               m.degrees(lo[3]), hi[4], protected, limit, remaining, slew, rating))
    write_csv(out/"straight.csv", "airspeed_mps,wind_mps,case,along_mps,cross_mps,ground_mps,crab_deg,stall_ratio", straight)
    write_csv(out/"orbits.csv", "airspeed_mps,wind_mps,radius_m,ground_min_mps,ground_max_mps,abs_crab_max_deg,"
              "air_rate_min_deg_s,air_rate_max_deg_s,bank_most_negative_deg,bank_least_negative_deg,"
              "load_max_g,stall_ratio_min,bank_limit_deg,bank_remaining_deg,bank_slew_sampled_deg_s,screen", orbits)
    panels = []
    for radius, plot_speeds in ((65, (10, 15, 20)), (160, (15, 20, 25))):
        # Three curves per panel to match the existing renderer palette.
        panels.append((f"R{radius} · bank remaining after 2° reserve (degrees)",
                       [(f"{speed} m/s", [(row[1], row[13]-RESERVE) for row in orbits
                                         if row[0] == speed and row[2] == radius]) for speed in plot_speeds],
                       False))
    panels.append(("Pure crosswind · absolute crab angle (degrees)",
                   [(f"{speed} m/s", [(row[1], abs(row[6])) for row in straight
                                      if row[0] == speed and row[2] == "cross_left"]) for speed in (10, 15, 25)], False))
    (out/"plots").mkdir(exist_ok=True)
    plot(out/"plots"/"steady-screen.svg", "FW-A3a · analytical screen · horizontal wind (m/s)", panels)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    assert triangle(15, 0, 0) == (15, 0, 15)
    assert triangle(10, -6, 0)[0] == 4
    assert m.isclose(turn(15, 65, 0, 0)[2], 15/65)
    ground, crab, _ = triangle(15, 2, 4)
    assert m.isclose(15*m.sin(crab)+4, 0, abs_tol=1e-12)
    assert m.isclose(15*m.cos(crab)+2, ground)
    for case in ((10, 0, 10), (10, -10, 0)):
        try:
            triangle(*case)
        except ValueError:
            continue
        raise AssertionError("expected infeasible wind triangle")
    study(args.output)


if __name__ == "__main__":
    main()
