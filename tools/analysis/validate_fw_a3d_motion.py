#!/usr/bin/env python3
"""Summarize the bounded FW-A3d-lite campaign using the existing A7 motion analysis."""

import argparse
import json
from collections import Counter
from math import degrees, dist, hypot
from pathlib import Path

from characterize_mission_motion import characterize, continuous, derivatives, observation_windows, read, statistics
from validate_mission_a4a import plot

WINDOWS = {"pre_gust": (0, 7), "gust_and_response": (7, 17), "sustained_turbulence": (17, float("inf"))}
METRICS = ("airspeed_mps", "ground_speed_mps", "vertical_mps", "altitude_error_m", "xte_m",
           "horizontal_accel_mps2", "accel_up_mps2", "roll_deg", "pitch_deg", "heading_deg", "omega_deg_s")
RELATIVE = ("translation_m", "vertical_absolute_m", "rotation_deg")


def observation_summary(states):
    summary = {}
    for hz in (15, 30, 60):
        pairs = [pair for span in continuous(states, 0.012) for pair in observation_windows(span, hz)]
        summary[str(hz)] = {key: statistics([pair[key] for pair in pairs]) for key in RELATIVE}
    return summary


def native_summary(rows, dt):
    wind = [r["wind"] for r in rows]
    models = [r["model"] for r in rows]
    limits = Counter(key for w in wind for key in w["response_saturation"])
    return {
        "ticks": len(rows),
        "min_actual_airspeed_mps": min(w["actual_airspeed_mps"] for w in wind),
        "min_stall_ratio": min(m["stall_ratio"] for m in models),
        "all_model_stall_checks_ok": all(m["stall_margin_ok"] for m in models),
        "min_north_ground_speed_mps": min(w["ground_velocity_enu_mps"][1] for w in wind),
        "max_abs_altitude_deviation_m": max(abs(r["webots_position"][2] - 45) for r in rows),
        "vector_residual_max_mps": max(dist(
            m["ground_velocity"], tuple(a+b for a, b in zip(w["air_velocity_enu_mps"], w["wind_enu_mps"])))
            for m, w in zip(models, wind)),
        "midpoint_residual_max_m": max((dist(
            tuple(b-a for a, b in zip(left["webots_position"], right["webots_position"])),
            tuple(dt*v for v in right["wind"]["integrated_midpoint_ground_velocity_enu_mps"]))
            for left, right in zip(rows, rows[1:])), default=None),
        "max_pose_readback_error_m": max(r["position_error_m"] for r in rows),
        "max_orientation_readback_error_rad": max(r["orientation_error_rad"] for r in rows),
        "max_bank_deg": degrees(max(abs(m["state"]["bank"]) for m in models)),
        "max_bank_rate_deg_s": degrees(max(abs(m["state"]["bank_rate"]) for m in models)),
        "max_pitch_rate_deg_s": degrees(max(abs(m["body_pitch_rate"]) for m in models)),
        "max_apparent_alpha_deg": degrees(max(abs(w["apparent_alpha_rad"]) for w in wind)),
        "max_apparent_sideslip_deg": degrees(max(abs(w["apparent_sideslip_rad"]) for w in wind)),
        "max_actual_flight_path_deg": degrees(max(abs(w["actual_flight_path_rad"]) for w in wind)),
        "response_limit_fraction": sum(bool(w["response_saturation"]) for w in wind) / len(wind),
        "response_component_limit_ticks": dict(limits),
        "raw_fluctuation_norm_mps": statistics([hypot(*(a-b for a,b in zip(w["wind_enu_mps"], w["mean_wind_enu_mps"]))) for w in wind]),
        "filtered_fluctuation_norm_mps": statistics([hypot(*w["filtered_advection_enu_mps"]) for w in wind]),
        "bank_bias_deg": statistics([degrees(w["bank_bias_rad"]) for w in wind]),
        "flight_path_bias_deg": statistics([degrees(w["flight_path_bias_rad"]) for w in wind]),
        "max_raw_gust_mps": max(hypot(*w["gust_enu_mps"]) for w in wind),
    }


def collect(directory, name):
    native = directory/f"{name}.jsonl"
    if not native.exists():
        suffix = "console" if name == "e2-light" else "flights.console"
        diagnostic = (directory/f"{name}.{suffix}").read_text().splitlines()[-1]
        return {"terminal": diagnostic, "windows": {}}, [], []
    with native.open() as stream:
        metadata, *ticks, terminal = map(json.loads, stream)
    summary = json.loads((directory/f"{name}.common.json").read_text())
    intervals = list(read(directory/f"{name}.intervals"))
    states = list(read(directory/f"{name}.states"))
    windows = {}
    display = []
    for key, (start, stop) in {"full": (0, float("inf")), **WINDOWS}.items():
        selected = [row for row in states if start <= row["simulation_time_s"] < stop]
        if len(selected) < 2:
            continue
        result, series = characterize(selected, summary, intervals, "straight")
        # A failed attempt may never enter tracking; characterize its committed prefix.
        tracking = result["windows"].get("moving_tracking")
        if key == "full":
            display = series
        if tracking is None:
            tracking = result["windows"]["entire_valid"] if "entire_valid" in result["windows"] else None
        if tracking is None:
            motion = [item for span in continuous(selected, 0.012) for item in derivatives(span)]
            metrics = {metric: statistics([row.get(metric) for row in motion], metric == "heading_deg")
                       for metric in METRICS}
            relative = observation_summary(selected)
        else:
            metrics = {metric: tracking["metrics"].get(metric) for metric in METRICS}
            relative = {hz: {metric: fields[metric] for metric in RELATIVE}
                        for hz, fields in tracking["relative_by_hz"].items()}
        windows[key] = {
            "bounds_s": [selected[0]["simulation_time_s"], selected[-1]["simulation_time_s"]],
            "motion": metrics, "relative_by_hz": relative,
            "native": native_summary([r for r in ticks if start <= r["webots_time_s"] < stop],
                                     metadata["aircraft"]["step_s"]),
        }
    manifest = json.loads((directory/f"{name}.jsonl.manifest.json").read_text())
    return {"terminal": terminal, "provenance": manifest, "windows": windows}, display, ticks


def figures(output, e1_series, e3_series, ticks, states):
    def lines(series, keys):
        return [(label, [(r["time_s"], r[key]) for r in series if r.get(key) is not None])
                for label, key in keys]

    plot(output/"long-straight.svg", "15 m/s moderate · 850 m northbound", [
        ("Roll and pitch (deg)", lines(e1_series, (("roll", "roll_deg"), ("pitch", "pitch_deg"))), False),
        ("Heading (deg ENU)", lines(e1_series, (("heading", "heading_deg"),)), False),
        ("Angular speed (deg/s)", lines(e1_series, (("angular speed", "omega_deg_s"),)), False),
        ("Vertical speed (m/s)", lines(e1_series, (("vertical speed", "vertical_mps"),)), False),
        ("Altitude (m)", lines(e1_series, (("altitude", "altitude_m"),)), False),
        ("Forcing and filtered advection (m/s)", [
            ("raw fluctuation", [(r["webots_time_s"], hypot(*(a-b for a,b in zip(
                r["wind"]["wind_enu_mps"], r["wind"]["mean_wind_enu_mps"])))) for r in ticks[::10]]),
            ("filtered fluctuation", [(r["webots_time_s"], hypot(*r["wind"]["filtered_advection_enu_mps"]))
                                      for r in ticks[::10]])], False),
        ("Response limits active per simulated second (%)", [("active", [
            (chunk[0]["webots_time_s"], 100*sum(bool(r["wind"]["response_saturation"]) for r in chunk)/len(chunk))
            for i in range(0,len(ticks),125) if (chunk := ticks[i:i+125])])], False),
    ])
    plot(output/"speed-and-margin.svg", "Ambient airspeed, ground speed and modeled stall ratio", [
        (f"{name} speed (m/s)", lines(series, (("air", "airspeed_mps"), ("ground", "ground_speed_mps"))), False)
        for name, series in (("15 m/s complete", e1_series), ("25 m/s valid prefix", e3_series))
    ] + [
        (f"{name} modeled stall ratio", lines(series, (("stall ratio", "stall_ratio"),)), False)
        for name, series in (("15 m/s complete", e1_series), ("25 m/s valid prefix", e3_series))
    ])
    pairs = list(observation_windows(states, 30))
    plot(output/"relative-pose-30hz.svg", "15 m/s moderate · 30 Hz aircraft-origin relative pose", [
        (label, [(label, [(i/30, p[key]) for i,p in enumerate(pairs,1)])], False)
        for label,key in (("Translation (m)", "translation_m"), ("Vertical displacement (m)", "vertical_absolute_m"),
                          ("Rotation (deg)", "rotation_deg"))
    ])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    runs = {name: collect(args.directory, name) for name in ("e1", "e2", "e2-light", "e3")}
    args.output.mkdir(exist_ok=True, parents=True)
    (args.output/"runtime-summary.json").write_text(json.dumps(
        {name: run[0] for name, run in runs.items()}, indent=2, allow_nan=False)+"\n")
    _, series, ticks = runs["e1"]
    figures(args.output, series, runs["e3"][1], ticks, list(read(args.directory/"e1.states")))


if __name__ == "__main__":
    main()
