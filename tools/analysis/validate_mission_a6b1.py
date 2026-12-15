#!/usr/bin/env python3
"""Join opt-in vertical diagnostics to Webots ticks and compare altitude behavior."""

import argparse
from collections import Counter
from itertools import zip_longest
import json
from math import acos, cos, degrees, hypot, sqrt
from pathlib import Path
from statistics import fmean

from validate_mission_a4a import load, plot

EXPERIMENTS = ("fixed", "tangent", "hold-resume", "uninterrupted", "mixed-control")


def read(path):
    rows = load(path)
    terminal = [r for r in rows if r["record"] == "terminal"]
    assert len(terminal) == 1 and terminal[0]["status"] == "complete"
    ticks = {r["tick"]: r for r in rows if r["record"] == "tick"}
    diagnostics = {r["tick"]: r for r in rows if r["record"] == "altitude"}
    assert len(diagnostics) == len(ticks) - 1
    samples = []
    previous = None
    for tick, r in ticks.items():
        if tick not in diagnostics:
            assert r["phase"] == "hold"
            continue
        a = diagnostics[tick]
        d = a["driver"]
        assert r["state_time"] == r["application_time"] == a["time"]
        assert d["command_mps"] == a["limited_command_mps"] == r["climb_command"]
        assert d["vertical_speed_mps"] == r["velocity"][2]
        assert abs(a["target_world_m"] - r["position"][2] - a["error_m"]) < 1e-10
        if d["update_reason"] == "translating_threshold":
            assert d["hold"] and d["horizontal_command_l1_mps"] > .10
            assert abs(d["command_mps"]) < .45
            assert d["reference_after_latch_m"] == d["reference_after_integration_m"]
        dt = r["interval"] or 0.008
        acceleration = [(v - old) / dt for v, old in zip(r["velocity"], previous["velocity"])] if previous else [0]*3
        previous = r
        samples.append(dict(r, altitude=a, driver=d, accel=acceleration))
    return samples


def world(row, field="reference_after_m"):
    return row["driver"][field] + row["driver"]["origin_world_m"]


def tilt(row):
    roll, pitch, _ = row["attitude"]
    return degrees(acos(cos(roll) * cos(pitch)))


def events(r):
    return r["events"] + [e["event"] for e in r.get("mixed", {}).get("events", [])]


def rms(values):
    return sqrt(fmean(v*v for v in values))


def report_window(label, rows):
    if not rows:
        return
    d = [r["driver"] for r in rows]
    cmd = [e["command_mps"] for e in d]
    internal_errors = [e["reference_after_m"] - e["altitude_relative_m"] for e in d]
    internal_targets = [world(r) for r in rows]
    biases = [-r["altitude"]["error_m"] for r in rows]
    print(f"  {label} n={len(rows)} {rows[0]['state_time']:.3f}–{rows[-1]['state_time']:.3f} s"
          f" | signed Z bias {fmean(biases):+.4f} m, RMS {rms(biases):.4f} m"
          f" | reference {min(internal_targets):.4f}–{max(internal_targets):.4f} m"
          f" | inner error mean {fmean(internal_errors):+.4f} m"
          f" | |command| avg/max {fmean(map(abs,cmd)):.4f}/{max(map(abs,cmd)):.4f} m/s"
          f" | below 0.45 {fmean(abs(v) < .45 for v in cmd):.1%}"
          f" | blocked {fmean(e['update_reason'] == 'translating_threshold' for e in d):.1%}"
          f" | updates {sum(e['reference_after_m'] != e['reference_before_m'] for e in d)}")
    print(f"    vertical speed RMS {rms(e['vertical_speed_mps'] for e in d):.4f} m/s"
          f" | tilt avg/max {fmean(map(tilt,rows)):.2f}/{max(map(tilt,rows)):.2f}°"
          f" | horiz accel RMS {rms(hypot(*r['accel'][:2]) for r in rows):.3f} m/s²"
          f" | collective avg/max {fmean(e['collective_target'] for e in d):.3f}/"
          f"{max(e['collective_target'] for e in d):.3f} rad/s"
          f" | motor API maximum ratio {max(abs(target)/limit for e in d for target,limit in zip(e['motor_targets'], e['motor_max'])):.2%}"
          f" | mode/reason {dict(Counter(e['update_reason'] for e in d))}")


def summarize(name, rows):
    print(name)
    print(f"  mission target {rows[0]['altitude']['target_world_m']} m; GPS origin {rows[0]['driver']['origin_world_m']} m")
    for r in rows:
        e = events(r)
        if any(key in e for key in ("altitude_acquired", "entry_acquired", "tracking_started", "approach_started",
                                    "endpoint_capture_started", "action_started", "action_completed", "hover_started",
                                    "hover_interrupted", "heading_prepare_started", "heading_prepared")):
            print(f"    {r['state_time']:.3f} {r['phase']} {','.join(e)}"
                  f" | Z {r['position'][2]:.4f} m, Vz {r['velocity'][2]:+.4f} m/s,"
                  f" ref pre/post {world(r, 'reference_before_m'):.4f}/{world(r):.4f} m")
    for block in sorted({r["altitude"]["block"] for r in rows}):
        group = [r for r in rows if r["altitude"]["block"] == block]
        start = next(r for r in group if "entry_acquired" in events(r))
        moving = [r for r in group if r["phase"] in ("accelerate", "tracking") and r["state_time"] < start["state_time"]+10]
        lowest = min(moving, key=lambda r: r["position"][2])
        print(f"  block {block} first 10 s: minimum {lowest['position'][2]:.4f} m at +"
              f"{lowest['state_time']-start['state_time']:.3f} s;"
              f" drop from entry {start['position'][2]-lowest['position'][2]:+.4f} m")
        accelerating = [r for r in moving if r["phase"] == "accelerate"]
        minimum = min(accelerating, key=lambda r: r["position"][2])
        print(f"    acceleration phase minimum {minimum['position'][2]:.4f} m at +"
              f"{minimum['state_time']-start['state_time']:.3f} s;"
              f" drop from entry {start['position'][2]-minimum['position'][2]:+.4f} m")
        tracking = [r for r in group if r["phase"] == "tracking"]
        composite = len({r["reference"]["source_item_id"] for r in tracking}) > 1
        cruise = [r for r in tracking if composite or r["state_time"] >= start["state_time"] + 10]
        for label, subset in (("acceleration/early tracking", moving), ("A6b cruise", cruise)):
            report_window(label, subset)
        if cruise and block == 1:
            stable = [r for r in cruise if r["driver"]["update_reason"] == "translating_threshold"
                      and abs(r["velocity"][2]) <= .01 and tilt(r) > 12]
            if stable:
                measured = stable[len(stable)//2]
                d = measured["driver"]
                factor = 1/sqrt(cos(measured["attitude"][0])*cos(measured["attitude"][1]))
                equivalent = d["collective_target"] * (1/d["tilt_compensation"] - 1/factor) / 2.5
                print(f"    example {measured['state_time']:.3f} s: measured tilt {tilt(measured):.3f}°,"
                      f" compensation {d['tilt_compensation']:.5f} vs unclipped {factor:.5f};"
                      f" equivalent hold-P error {equivalent:.3f} m at same collective target")
            changed = [r for r in cruise if r["driver"]["reference_after_m"] != r["driver"]["reference_before_m"]]
            if changed:
                print(f"    first/last cruise reference change {changed[0]['state_time']:.3f}/"
                      f"{changed[-1]['state_time']:.3f} s")
        for phase in ("approach", "settling", "hover", "heading_prepare"):
            report_window(phase, [r for r in group if r["phase"] == phase])
    print()


def graphs(directory, name, rows, comparison):
    phases = {"takeoff": 0, "acquire": 1, "accelerate": 2, "tracking": 3,
              "approach": 4, "settling": 5, "hover": 6, "heading_prepare": 7, "braking": 8}
    t_resume = next(r["state_time"] for r in rows if r["altitude"]["block"] == 1 and "entry_acquired" in events(r))
    t_end = next(r["state_time"] for r in rows if r["altitude"]["block"] == 1 and "approach_started" in events(r))
    zoom = [r for r in rows if t_resume-12 <= r["state_time"] <= t_end+3]
    def series(group, label, field, origin=0):
        return label, [(r["state_time"]-origin, field(r)) for r in group]
    def span(group, label, field):
        return series(group[::8], label, field)
    def overview(group):
        return [span(group, "Actual", lambda r: r["position"][2]), span(group, "Internal", world),
                span(group, "Authored", lambda r: r["altitude"]["target_world_m"])]
    plot(directory / f"{name}-altitude.svg", f"A6b.1 · {name} out-and-back · simulation seconds", [
        ("Full run. World-up altitude (m)", overview(rows), False),
        ("Return zoom. World-up altitude (m)", overview(zoom), False),
        ("Return zoom. Actual minus authored (m)", [span(zoom, "Signed altitude bias", lambda r: -r["altitude"]["error_m"])], False),
        ("Vertical command (m/s). Raw, delivered and positive hold threshold", [
            span(zoom, "Raw", lambda r: r["altitude"]["raw_command_mps"]),
            span(zoom, "Delivered", lambda r: r["driver"]["command_mps"]),
            span(zoom, "+0.45 threshold", lambda r: .45)], False),
        ("Reference step (m per tick). Includes clamps and mode-entry latch", [
            series(zoom, "Step", lambda r: r["driver"]["reference_after_m"]-r["driver"]["reference_before_m"])], False),
        ("Combined tilt (deg) and compensation cap", [span(zoom, "Measured tilt", tilt),
                                                      span(zoom, "12° cap", lambda r: 12)], False),
        ("Ground speed (m/s) and horizontal acceleration (m/s²)", [
            span(zoom, "Ground speed", lambda r: hypot(*r["velocity"][:2])),
            span(zoom, "Horiz. acceleration", lambda r: hypot(*r["accel"][:2]))], False),
        ("Vertical speed (m/s) and acceleration (m/s²)", [
            span(zoom, "Vertical speed", lambda r: r["velocity"][2]),
            span(zoom, "Vert. acceleration", lambda r: r["accel"][2])], False),
        ("Phase code. 2 Accelerate · 3 Track · 4 Approach · 5 Settle · 7 Prepare", [
            series(zoom, "Phase", lambda r: phases[r["phase"]])], False),
    ])
    first = next(r["state_time"] for r in rows if "entry_acquired" in events(r))
    single = next(r["state_time"] for r in comparison if "entry_acquired" in events(r))
    traces = [(rows, "Initial", first), (rows, "Resumed", t_resume), (comparison, "Uninterrupted", single)]
    def aligned(field):
        return [series([r for r in group if 0 <= r["state_time"]-origin <= 13][::8], label, field, origin)
                for group, label, origin in traces]
    plot(directory / f"{name}-acceleration.svg", f"A6b.1 · {name} elapsed seconds since moving entry", [
        ("World-up aircraft altitude (m)", aligned(lambda r: r["position"][2]), False),
        ("Internal setpoint in world-up coordinates (m)", aligned(world), False),
        ("Measured combined tilt (deg)", aligned(tilt), False),
    ])


def compare(left, right):
    def native(path):
        with path.open() as stream:
            for line in stream:
                if not line.startswith('{"record":"altitude",'):
                    yield line
    count = 0
    for a, b in zip_longest(native(left), native(right)):
        assert a == b, (left, right, count)
        count += 1
    print(f"Parity {left.name} vs {right.name}: {count} original JSONL records byte-identical.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", type=Path)
    parser.add_argument("--baseline", type=Path)
    parser.add_argument("--plots", type=Path)
    opt = parser.parse_args()
    if opt.baseline:
        compare(opt.logs/"fixed-off.jsonl", opt.baseline/"out-fixed.jsonl")
        for name in ("fixed", "tangent"):
            compare(opt.logs/f"{name}.jsonl", opt.baseline/f"out-{name}.jsonl")
        compare(opt.logs/"mixed-control.jsonl", opt.baseline/"mixed-tangent.jsonl")
    comparison = read(opt.logs/"uninterrupted.jsonl") if opt.plots else None
    for name in EXPERIMENTS:
        samples = read(opt.logs/f"{name}.jsonl")
        summarize(name, samples)
        if opt.plots and name in ("fixed", "tangent"):
            opt.plots.mkdir(parents=True, exist_ok=True)
            graphs(opt.plots, name, samples, comparison)


if __name__ == "__main__":
    main()
