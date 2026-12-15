#!/usr/bin/env python3
"""Evaluate the bounded collective compensation ablation with existing mission windows."""

import argparse
import json
from math import cos, degrees, hypot, radians, sqrt, tan
from pathlib import Path
from statistics import fmean

from validate_mission_a4a import load, plot, speed, stats
from validate_mission_a4b import load_trace, raw_accel, tilt as attitude_tilt
from validate_mission_a4c import percentile
from validate_mission_a4e import kinematics, signed_angle
from validate_mission_a5 import metrics, wrap
from validate_mission_a6b import summarize as lifecycle_summary
from validate_mission_a6b1 import events, read, tilt, world

PRIMARY = {"fixed": 1, "tangent": 1, "hold-resume": 1, "uninterrupted": 0, "mixed-control": 1}
CLOSURE = {
    "straight-stop": "straight-stop", "straight-hover": "straight-hover",
    "fixed": "out-fixed", "tangent": "out-tangent", "orbit-hover": "orbit",
    "mixed-fixed": "mixed-fixed", "mixed-control": "mixed-tangent", "multi": "multi", "short": "short",
}


def primary_window(rows, block, *, orbit=False):
    group = [r for r in rows if r["altitude"]["block"] == block]
    tracked = [r for r in group if r["phase"] == "tracking"]
    entry = next(r["state_time"] for r in group if "entry_acquired" in events(r))
    beginning = tracked[0]["state_time"] + 15 if orbit else entry + 10
    return entry, [r for r in tracked if r["state_time"] >= beginning]


def summary(rows, bound):
    driver = [r["driver"] for r in rows]
    for r, d in zip(rows, driver):
        roll, pitch = r["attitude"][:2]
        expected = 1/sqrt(max(cos(roll)*cos(pitch), cos(radians(bound))))
        assert abs(d["tilt_compensation"]-expected) < 1e-12
        if "compensation_limit_rad" in d:
            assert abs(degrees(d["compensation_limit_rad"])-bound) < 1e-10
            assert (d["measured_roll_rad"], d["measured_pitch_rad"]) == (roll, pitch)
            assert d["collective_target"] == d["uncompensated_collective"] * d["tilt_compensation"]
    error = [-r["altitude"]["error_m"] for r in rows]
    print(f"  C{int(bound == 25)} {rows[0]['state_time']:.3f}–{rows[-1]['state_time']:.3f} s n={len(rows)}"
          f" | signed altitude bias {fmean(error):+.5f} m; RMS/p95/max {stats(error)}"
          f" | target {rows[0]['altitude']['authored_altitude_m']:.3f} m"
          f" | actual altitude {min(r['position'][2] for r in rows):.4f}–{max(r['position'][2] for r in rows):.4f} m")
    references = [world(r) for r in rows]
    error_inner = [d["reference_after_m"] - d["altitude_relative_m"] for d in driver]
    print(f"    world ref {min(references):.5f}–{max(references):.5f} m; mean hold error {fmean(error_inner):+.5f} m"
          f" | raw/limited mean {fmean(r['altitude']['raw_command_mps'] for r in rows):+.5f}/"
          f"{fmean(d['command_mps'] for d in driver):+.5f} m/s; blocked "
          f"{fmean(d['update_reason'] == 'translating_threshold' for d in driver):.2%}; updates "
          f"{sum(d['reference_before_m']!=d['reference_after_m'] for d in driver)}"
          f" | Vz RMS/p95/max {stats(r['velocity'][2] for r in rows)}"
          f" | h-accel RMS/p95/max {stats(hypot(*r['accel'][:2]) for r in rows)}"
          f" | Vz acceleration RMS/p95/max {stats(r['accel'][2] for r in rows)}")
    print(f"    measured tilt mean {fmean(map(tilt,rows)):.3f}°; applied bound {bound}°;"
          f" factor mean {fmean(d['tilt_compensation'] for d in driver):.6f}"
          f" | mean uncompensated/compensated collective "
          f"{fmean(d.get('uncompensated_collective',d['collective_target']/d['tilt_compensation']) for d in driver):.3f}/"
          f"{fmean(d['collective_target'] for d in driver):.3f} rad/s"
          f" | peak motor request {max(abs(v) for d in driver for v in d['motor_targets']):.3f} rad/s")


def charts(target, name, pair):
    def compare(field):
        return [(tag, [(r["state_time"]-entry,field(r)) for r in rows[::12]])
                for tag, entry, rows in pair]
    def target_line(value, label):
        _, entry, rows = pair[0]
        return label, [(rows[0]["state_time"]-entry,value),(rows[-1]["state_time"]-entry,value)]
    def driver(key):
        return lambda r: r["driver"][key]
    phase = {"takeoff":0, "acquire":1, "accelerate":2, "tracking":3, "approach":4,
             "settling":5, "hover":6, "heading_prepare":7, "braking":8, "hold":9}
    plot(target, f"A6b.2 · {name} · seconds from moving entry", [
        ("Position (m world-up)", compare(lambda r: r["position"][2])
         + [target_line(pair[0][2][0]["altitude"]["target_world_m"], "Authored")], False),
        ("Retained reference (m world-up)", compare(world), False),
        ("Internal altitude tracking error (m)",
         compare(lambda r: r["driver"]["reference_after_m"]-r["driver"]["altitude_relative_m"]), False),
        ("Vertical speed correction (m/s) and translating integration threshold",
         compare(driver("command_mps")) + [target_line(.45,"+0.45 threshold")], False),
        ("Measured combined tilt (deg)", compare(tilt), False),
        ("Applied compensation factor", compare(driver("tilt_compensation")), False),
        ("Uncompensated collective (rad/s)",
         compare(lambda r: r["driver"].get("uncompensated_collective",
                 r["driver"]["collective_target"]/r["driver"]["tilt_compensation"])), False),
        ("Compensated collective (rad/s)", compare(driver("collective_target")), False),
        ("Horizontal speed (m/s)", compare(speed), False),
        ("Horizontal acceleration (m/s²)", compare(lambda r: hypot(*r["accel"][:2])), False),
        ("Stationary gate (1 = satisfied)", compare(lambda r: int(r.get("mixed", {}).get("gate_valid",False))), False),
        ("Phase. 2 Accelerate · 3 Track · 4 Approach · 5 Settle · 6 Hover · 7 Prepare",
         compare(lambda r: phase[r["phase"]]), False),
    ])


def assess_continuous(root, name):
    meta, rows, terminal = load_trace(root, name)
    orbit = name == "orbit"
    tangent = name != "rectangle-fixed"
    tracking = [r for r in rows if r["phase"] == "tracking"]
    stable = [r for r in tracking if r["state_time"] >= tracking[0]["state_time"]+15]
    group = stable if orbit else tracking
    result = metrics(group)
    target = meta["profile"]["speed"]["target_mps"]
    sampled_speed = stats(speed(r)-target for r in group)
    slew = meta["reference_slew_mps2"]
    changes = list(kinematics(stable,meta["dt"]))
    reference = [r["reference_headroom"] for r in stable]
    reserves = (
        7-percentile([hypot(*d["pre_limit_enu"]) for d in reference],.95),
        slew-percentile([r["demand"] for r in changes],.95),
        1.2-percentile([abs(d["cross_track_correction"]) for d in reference],.95),
        4.5-percentile([raw_accel(r) for r in stable],.95),
        25-percentile([attitude_tilt(r["authority"]["attitude_target"]) for r in stable],.95),
    )
    saturation = (fmean(d["vector_clipped"] for d in reference),
                  fmean(r["limited"] for r in changes),
                  fmean(abs(d["cross_track_correction"]) >= 1.2-1e-8 for d in reference),
                  fmean(raw_accel(r) > 4.5 for r in stable),
                  fmean(hypot(*r["authority"]["accel_limited"]) >= 9.81*tan(radians(25)) for r in stable),
                  fmean(abs(r["yaw_command"]) >= .6-1e-8 for r in stable))
    cross = result["cross"]
    conditions = {
        "speed": abs(result["speed_mean"]-target) <= .25 and sampled_speed[0] <= .5,
        "path": cross[0] <= (1 if orbit else 2) and (orbit or cross[2] <= 5),
        "altitude": result["altitude"][0] <= .5,
        "heading": result["heading"][0] <= 3 and (not tangent or result["heading"][1] <= 5),
        "reserve": all(v >= lim for v,lim in zip(reserves,(.08,.195,.15,.25,1.5))),
        "limiters": max(saturation) < .01,
        "span": stable[-1]["state_time"]-stable[0]["state_time"] >= 10,
        "lifecycle": terminal["status"] == "complete" and rows[-1]["laps"] == 2
                     and sum(r["events"].count("lap_completed") for r in rows) == 2
                     and sum(r["events"].count("mission_completed") for r in rows) == 1
                     and not any("overspeed_guard" in r["events"] for r in rows)
                     and all(r["tick"] == i and r["command_age"] == 0 for i,r in enumerate(rows,1)),
    }
    if tangent:
        conditions["alignment"] = (result["beta"][0] <= 5 and result["beta"][1] <= 10
                                   and result["lateral"][0] <= .4 and result["forward_fraction"] >= .99)
    if orbit:
        positions = [(r["position"][0],r["position"][1]-30) for r in rows
                     if r["phase"] in ("accelerate","tracking")]
        sweep = degrees(sum(signed_angle(x,y) for x,y in zip(positions,positions[1:])))
        conditions["directed_revolutions"] = sweep <= -710
        print(f"  physical orbit sweep {sweep:.3f}°")
    print(f"{name} continuous {terminal}; min active speed {min(map(speed,tracking)):.4f}")
    print(f"  RMS/p95/max metrics {result}; speed error {sampled_speed}")
    print(f"  A4e p95 reserves {reserves}; cap fractions {saturation}; acceptance {conditions}")
    return all(conditions.values())


def mixed_check(source, label, path):
    rows = load(path)
    ticks = [r for r in rows if r["record"] == "tick"]
    actions = rows[0]["mixed_mission"]
    events_by_tick = [(r,e) for r in ticks for e in r["mixed"]["events"]]
    observed = [e["item"] for _,e in events_by_tick if e["event"] == "action_completed"]
    assert observed == [a["item_id"] for a in actions["actions"] if a["kind"] != "move"]
    assert sum(r["events"].count("mission_completed") for r in ticks) == 1
    assert sum(e["event"] == "block_started" for _,e in events_by_tick) == actions["moving_blocks"]
    assert sum(e["event"] == "block_completed" for _,e in events_by_tick) == actions["moving_blocks"]
    expected_laps = 1 if label == "orbit-hover" else 0
    assert sum(r["events"].count("lap_completed") for r in ticks) == expected_laps
    assert rows[-1]["status"] == "complete"
    print(f"{source} {label} {rows[-1]}")
    lifecycle_summary(ticks)
    gates = [
        r["mixed"]["horizontal_error_m"] <= .5 and abs(r["mixed"]["altitude_error_m"]) <= .5
        and speed(r) <= .15 and abs(r["velocity"][2]) <= .15
        and abs(degrees(wrap(r["mixed"]["arrival_heading_rad"] - r["attitude"][2]))) <= 3
        for r,e in events_by_tick if e["event"] == "action_completed"
    ]
    approaches = [r for r,e in events_by_tick if e["event"] == "endpoint_capture_started"]
    for capture in approaches:
        block = capture["mixed"]["block"]
        end = next(r for r,e in events_by_tick
                   if e["event"] == "block_completed" and e["block"] == block)
        interval = [r for r in ticks if capture["state_time"] <= r["state_time"] <= end["state_time"]]
        gates.append(end["state_time"]-capture["state_time"] <= 25 and
                     max(r["mixed"]["endpoint_along_m"] or 0 for r in interval) <= 3)
    for block in range(actions["moving_blocks"]):
        start = next(r for r,e in events_by_tick if e["event"] == "block_started" and e["block"] == block)
        track = [r for r in ticks if r["mixed"]["block"] == block and r["phase"] == "tracking"]
        composite = len({r["reference"]["source_item_id"] for r in track}) > 1
        group = [r for r in track if composite or r["state_time"] >= start["state_time"]+10]
        if group:
            m = metrics(group)
            gates.append(m["cross"][0] <= 2 and m["cross"][2] <= 5 and m["altitude"][0] <= .5
                         and stats(speed(r)-5 for r in group)[0] <= .5 and m["heading"][0] <= 3)
            if "tangent_heading" in group[0]:
                gates.append(m["beta"][0] <= 5 and m["lateral"][0] <= .4 and m["forward_fraction"] >= .99)
    for _,e in events_by_tick:
        if e["event"] == "heading_prepared":
            gates.append(abs(degrees(e["residual_rad"])) <= 3)
    print(f"  mixed acceptance {all(gates)}")
    return all(gates)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for argument in ("c0_primary", "c0_mixed", "c0_fresh", "c1", "plots"):
        parser.add_argument(argument,type=Path)
    args = parser.parse_args()
    args.plots.mkdir(parents=True, exist_ok=True)
    for name,block in (*PRIMARY.items(), ("orbit",0)):
        print(f"Control comparison {name}")
        baseline = args.c0_fresh if name == "orbit" else args.c0_primary
        aligned = []
        for tag,dirpath,bound in (("C0", baseline,12), ("C1",args.c1,25)):
            path = dirpath/f"{name}.jsonl"
            with path.open() as stream:
                meta = json.loads(next(stream))
            if tag == "C0":
                baseline_meta = meta
            else:
                assert meta == baseline_meta
            rows = read(path)
            entry, window = primary_window(rows,block,orbit=name=="orbit")
            summary(window,bound)
            hover = [r for r in rows if r["phase"] == "hover"]
            if hover:
                print(f"    {tag} hover resets {sum('hover_interrupted' in events(r) for r in rows)};"
                      f" vertical error max in valid hover "
                      f"{max(abs(r['altitude']['error_m']) for r in hover if r['mixed']['gate_valid']):.4f} m")
            selected = [r for r in rows if entry-12 <= r["state_time"] <= (window[-1]["state_time"]+2)]
            aligned.append((tag,entry,selected))
        if name in ("fixed","tangent","uninterrupted","orbit","mixed-control"):
            charts(args.plots/f"{name}.svg",name,aligned)
    accepted = []
    for name,baseline in CLOSURE.items():
        mixed_check("C0",name,args.c0_mixed/f"{baseline}.jsonl")
        accepted.append(mixed_check("C1",name,args.c1/f"{name}.jsonl"))
    for name in ("orbit","rectangle-tangent","rectangle-fixed"):
        accepted.append(assess_continuous(args.c1,name))
    if not all(accepted):
        raise SystemExit("Corrected flight acceptance missed")


if __name__ == "__main__":
    main()
