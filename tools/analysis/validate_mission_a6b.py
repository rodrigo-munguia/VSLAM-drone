#!/usr/bin/env python3
"""Derive stop, hover, cruise and lifecycle evidence from native Webots logs."""

import argparse
from collections import Counter
from math import atan2, degrees, hypot
from pathlib import Path

from validate_mission_a4a import heading_error, load, plot, stats

from webot_package.mission_contract import load_mission
from webot_package.mission_geometry import compile_mission


def summarize(rows):
    batches = {}
    events = []
    starts = {}
    for r in rows:
        mixed = r["mixed"]
        for event in mixed["events"]:
            events.append((r, event))
            if event["event"] == "block_started":
                starts[event["block"]] = r["state_time"]
        batches.setdefault(mixed["block"], []).append(r)
    ordinary = Counter(event for r in rows for event in r["events"])
    counts = Counter(event["event"] for _, event in events)
    print(f"  native events: {dict(ordinary)}; mixed events: {dict(counts)}")
    assert all(r["tick"] == index and r["command_age"] == 0
               and r["state_time"] == r["application_time"] == r["generation_time"]
               for index, r in enumerate(rows, 1))
    for block, group in batches.items():
        moving = [r for r in group if r["phase"] in ("accelerate", "tracking", "approach")]
        tracking = [r for r in group if r["phase"] == "tracking"]
        if not moving:
            continue
        composite = len({r["reference"]["source_item_id"] for r in tracking}) > 1
        cruise = [r for r in tracking if composite or r["state_time"] >= starts[block] + 10]
        print(f"  block {block}: peak moving {max(r['mixed']['ground_speed_mps'] for r in moving):.3f} m/s;"
              f" max active target {max(r['mixed']['active_target_mps'] for r in moving):.3f} m/s")
        if cruise:
            print(f"    cruise {cruise[0]['state_time']:.3f}–{cruise[-1]['state_time']:.3f} s;"
                  f" XTE/speed/altitude/heading RMS,p95,max "
                  f"{stats(r['projection']['cross_track'] for r in cruise)} "
                  f"{stats(r['mixed']['ground_speed_mps']-r['mixed']['cruise_target_mps'] for r in cruise)} "
                  f"{stats(r['position'][2]-r['reference']['position'][2] for r in cruise)} "
                  f"{stats(map(heading_error, cruise))}")
            body = [r["measured_body"] for r in cruise if r["mixed"]["ground_speed_mps"] >= 2]
            if body and "tangent_heading" in cruise[0]:
                print(f"    tangent velocity angle/lateral RMS,p95,max "
                      f"{stats(degrees(atan2(y,x)) for x,y in body)} "
                      f"{stats(y for _,y in body)}; positive forward {sum(x > 0 for x,_ in body)/len(body):.3%}")
    hover_start = None
    capture = None
    for row, event in events:
        mixed, time = row["mixed"], row["state_time"]
        kind = event["event"]
        detail = ""
        if kind == "approach_started":
            approach = [r for r in batches[mixed["block"]] if r["phase"] == "approach"]
            if len(approach) > 1:
                # A short leg can enter the envelope while still accelerating.
                peak = max(range(len(approach)), key=lambda i: approach[i]["mixed"]["ground_speed_mps"])
                if peak < len(approach) - 1:
                    approach = approach[peak:]
                speed = (approach[0]["mixed"]["ground_speed_mps"], approach[-1]["mixed"]["ground_speed_mps"])
                reference = (hypot(*approach[0]["command_enu"]), hypot(*approach[-1]["command_enu"]))
                span = approach[-1]["state_time"] - approach[0]["state_time"]
                detail = f" measured {speed[0]:.3f}→{speed[1]:.3f} m/s;"
                detail += f" mean deceleration {(speed[0]-speed[1])/span:.3f} m/s²;"
                detail += f" reference {reference[0]:.3f}→{reference[1]:.3f} m/s"
        elif kind == "endpoint_capture_started":
            capture = row
        elif kind == "block_completed" and capture is not None:
            interval = batches[mixed["block"]]
            if row["mixed"]["endpoint_along_m"] is not None:
                directed = [r["mixed"]["endpoint_along_m"] for r in interval
                            if capture["state_time"] <= r["state_time"] <= time
                            and r["mixed"]["endpoint_along_m"] is not None]
                overshoot = max(0, *directed)
                recovery = max(0, overshoot - directed[-1]) if overshoot else 0
                detail = (f" settle {time-capture['state_time']:.3f} s;"
                          f" overshoot {overshoot:.3f} m; directed recovery {recovery:.3f} m;"
                          f" settled XY {mixed['horizontal_error_m']:.3f} m,"
                          f" altitude {mixed['altitude_error_m']:.3f} m,"
                          f" XY/Z speed {mixed['ground_speed_mps']:.3f}/{abs(row['velocity'][2]):.3f} m/s;"
                          f" settled ENU {tuple(round(v, 3) for v in row['position'])}")
            capture = None
        elif kind == "hover_started":
            hover_start = time
        elif kind == "action_completed" and event["kind"] == "hover":
            valid = [r for r in rows if hover_start <= r["state_time"] < time] + [row]
            # The completion tick can already be publishing the next action's gate.
            assert all(r["mixed"]["gate_valid"] for r in valid[:-1])
            assert abs(event["valid_seconds"] - mixed["hover_seconds"]) <= 0.008 + 1e-8
            detail = (f" peak XY/altitude error "
                      f"{max(r['mixed']['horizontal_error_m'] for r in valid):.3f}/"
                      f"{max(abs(r['mixed']['altitude_error_m']) for r in valid):.3f} m")
        print(f"    {time:8.3f} s {event}{detail}")
    return counts


def charts(directory, rows, mission):
    moving = [r for r in rows if r["projection"]]
    actual = [r["position"][:2] for r in moving[::12]]
    stops = [r for r in rows if any(e["event"] == "action_completed" and e["kind"] == "stop"
                                     for e in r["mixed"]["events"])]
    path = compile_mission(load_mission(mission))
    authored = [block.evaluate(min(block.length, i)).position[:2]
                for block in path.paths for i in range(int(block.length)+2)]
    xy = [("Aircraft", actual), ("Authored", authored)]
    stationary = [r for r in rows if r["mixed"]["stationary_position"]]
    approach = [r for r in rows if r["phase"] == "approach"]
    t = lambda r: r["state_time"]
    speed = lambda r: r["mixed"]["ground_speed_mps"]
    def series(group, label, field, x=t):
        return label, [(x(r), field(r)) for r in group[::8]]
    phases = {"takeoff": 0, "acquire": 1, "accelerate": 2, "tracking": 3, "approach": 4,
              "settling": 5, "hover": 6, "heading_prepare": 7, "braking": 8, "hold": 9}
    stopping = [r for r in stationary if r["phase"] == "settling"]
    stop_point = stops[0]["mixed"]["stationary_position"]
    endpoint = [r["position"][:2] for r in stopping[::5]]
    target = [(stop_point[0]-0.2, stop_point[1]), (stop_point[0]+0.2, stop_point[1])]
    settled = [stops[0]["position"][:2], endpoint[-1]]
    plot(directory / "mixed-trajectory.svg", "A6b · Tangent heading, hover and resume", [
        ("ENU trajectory (m). East horizontal, north vertical", xy, True),
        ("Endpoint detail (m). Horizontal bar marks authored northing",
         [("Capture trace", endpoint), ("Authored stop", target), ("Settled point to hover entry", settled)], True),
        ("Approach speed (m/s) by remaining path distance (m)",
         [series(approach, "Aircraft", speed, lambda r: r["mixed"]["remaining_m"]),
          series(approach, "Active target", lambda r: r["mixed"]["active_target_mps"],
                 lambda r: r["mixed"]["remaining_m"])], False),
    ])
    plot(directory / "mixed-timeline.svg", "A6b · Native Webots telemetry (simulation seconds)", [
        ("Speed (m/s) and trim (m/s)", [series(rows, "Ground speed", speed),
         series(rows, "Reference", lambda r: hypot(*r["command_enu"])),
         series(rows, "Trim", lambda r: r["mixed"]["speed_trim_mps"])], False),
        ("Stationary horizontal error (m)", [series(stationary, "Position error",
         lambda r: r["mixed"]["horizontal_error_m"])], False),
        ("Stationary altitude (m)", [series(stationary, "Actual", lambda r: r["position"][2]),
         series(stationary, "Authored", lambda r: r["mixed"]["stationary_position"][2])], False),
        ("Heading (deg, wrapped)", [series(stationary, "Actual", lambda r: degrees(r["attitude"][2])),
         series(stationary, "Reference", lambda r: degrees(r["heading_ref"]))], False),
        ("Phase code. 2 Accel · 3 Track · 4 Approach · 5 Settle · 6 Hover · 7 Align · 8 Brake",
         [series(rows, "Phase", lambda r: phases[r["phase"]])], False),
    ])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", nargs="+", type=Path)
    parser.add_argument("--plot-dir", type=Path)
    parser.add_argument("--plot-mission", type=Path)
    args = parser.parse_args()
    for log in args.logs:
        rows = load(log)
        ticks = [r for r in rows if r["record"] == "tick"]
        terminal = rows[-1]
        print(log.stem, terminal)
        counts = summarize(ticks)
        if terminal["status"] == "complete":
            actions = rows[0]["mixed_mission"]
            completed = [e["item"] for r in ticks for e in r["mixed"]["events"]
                         if e["event"] == "action_completed"]
            assert completed == [a["item_id"] for a in actions["actions"] if a["kind"] != "move"]
            assert counts["block_started"] == counts["block_completed"] == actions["moving_blocks"]
            assert sum(r["events"].count("mission_completed") for r in ticks) == 1
        if args.plot_dir and log.stem == "mixed-tangent":
            args.plot_dir.mkdir(parents=True, exist_ok=True)
            charts(args.plot_dir, ticks, args.plot_mission)


if __name__ == "__main__":
    main()
