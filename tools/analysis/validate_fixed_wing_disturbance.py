#!/usr/bin/env python3
"""Validate FW-A3c native runs and summarize A7 aircraft-origin motion."""

import argparse
import json
from math import acos, degrees, dist, exp, sqrt
from pathlib import Path
from statistics import fmean, pvariance

from validate_mission_a4a import plot

CASES = ("gust","light","moderate","rectangle","seed43","disabled")


def read_run(directory, name):
    with (directory/f"{name}.jsonl").open() as stream:
        meta = json.loads(next(stream))
        rows = [json.loads(line) for line in stream]
    result = rows.pop()
    assert result["record"] == "mission_terminal"
    return meta,rows,result


def rms(values):
    return sqrt(fmean(v*v for v in values))


def flight(directory, name):
    meta,rows,terminal = read_run(directory,name)
    states = [r["model"]["state"] for r in rows]
    winds = [r["wind"] for r in rows]
    assert terminal["status"] == "complete", (name,terminal)
    assert terminal["last_valid_tick"] == rows[-1]["tick"]
    assert sum(r["guidance"]["events"].count("mission_completed") for r in rows) == 1
    assert all(r["tick"] == i and r["position_error_m"] <= 1e-5
               and r["orientation_error_rad"] <= 1e-5 and r["time_error_s"] <= 1e-8
               and r["model"]["stall_margin_ok"] for i,r in enumerate(rows))
    xte = [r["guidance"]["tracking"]["projection"]["cross_track"] for r in rows]
    z = [r["guidance"]["tracking"]["altitude_error"] for r in rows]
    ground = [r["model"]["ground_velocity"] for r in rows]
    residual = max(dist(v, tuple(a+b for a,b in zip(w["air_velocity_enu_mps"],w["wind_enu_mps"])))
                   for v,w in zip(ground,winds))
    closure = max(dist(v,w["ground_velocity_enu_mps"]) for v,w in zip(ground,winds))
    consistency = max(dist(
        tuple(b-a for a,b in zip(states[i]["position"],states[i+1]["position"])),
        tuple(.5*(x+y)*meta["aircraft"]["step_s"] for x,y in zip(ground[i],ground[i+1])))
        for i in range(len(rows)-1))
    dt = meta["aircraft"]["step_s"]
    midpoint = max(dist(
        tuple(b-a for a,b in zip(states[i]["position"],states[i+1]["position"])),
        tuple(dt*v for v in winds[i+1]["integrated_midpoint_ground_velocity_enu_mps"]))
        for i in range(len(rows)-1))
    attitude_step = max(degrees(acos(max(-1.,min(1.,.5*(sum(a*b for a,b in zip(
        left["webots_orientation"],right["webots_orientation"]))-1)))))
        for left,right in zip(rows,rows[1:]))
    assert residual < 1e-12 and closure == 0 and midpoint < 1e-10 and attitude_step < 2
    assert rms(xte) <= 6 and max(map(abs,xte)) <= 15 and rms(z) <= 2 and max(map(abs,z)) <= 5
    motion = json.loads((directory/f"{name}.motion.json").read_text())
    steady = motion["windows"]["moving_tracking"]
    metrics = steady["metrics"]
    return dict(terminal_time_s=rows[-1]["webots_time_s"],xte_rms_m=rms(xte),xte_max_m=max(map(abs,xte)),
                altitude_rms_m=rms(z),altitude_max_m=max(map(abs,z)),vector_closure_max_mps=residual,
                displacement_trapezoid_residual_max_m=consistency,
                displacement_midpoint_residual_max_m=midpoint, maximum_adjacent_attitude_deg=attitude_step,
                actual_airspeed_range_mps=[func(w["actual_airspeed_mps"] for w in winds) for func in (min,max)],
                stall_ratio_min=min(r["model"]["stall_ratio"] for r in rows),
                completed_laps=rows[-1]["guidance"]["progress"]["completed_laps"],
                seed=meta["disturbance"]["effective_seed"],
                saturated_ticks=sum(bool(w["response_saturation"]) for w in winds),
                tracking_motion={k:metrics[k] for k in ("ground_speed_mps","vertical_mps","roll_deg",
                    "pitch_deg","heading_deg","omega_deg_s","horizontal_accel_mps2","accel_up_mps2")},
                relative_pose=steady["relative_by_hz"])


def forcing_evidence():
    from webot_package.environmental_disturbance import Environment, LATTICE_S
    from webot_package.environmental_wind import CALM
    env = Environment(2,"statistics",CALM,123,(),(.4,.8,.2),(.2,.5,.1))
    nodes = env.timeline(4000).nodes
    result = []
    for axis, target_sigma, tau in zip(zip(*nodes), env.sigma,env.correlation_s):
        mean = fmean(axis)
        variance = pvariance(axis)
        correlation = fmean((a-mean)*(b-mean) for a,b in zip(axis,axis[1:]))/variance
        result.append(dict(n=len(nodes),mean_mps=mean,sigma_mps=sqrt(variance),target_sigma_mps=target_sigma,
                           lag1=correlation,target_lag1=exp(-LATTICE_S/tau)))
    return result


def figures(directory, out):
    rows = {name:json.loads((directory/f"{name}.series.json").read_text())
            for name in ("moderate","disabled","light","calm","constant","rectangle")}
    def compare(names, field):
        return [(name,[(r["time_s"],r[field]) for r in rows[name][::3] if r.get(field) is not None])
                for name in names]
    plot(out/"response-ablation.svg","Northbound straight · light and moderate, with moderate response ablation",[
        (label,compare(("light","moderate","disabled"),field),False)
        for label,field in (("Ground-horizontal speed (m/s)","ground_speed_mps"),("Vertical velocity (m/s)","vertical_mps"),
                            ("Euler roll (deg)","roll_deg"),("Euler pitch (deg)","pitch_deg"),
                            ("Heading (deg)","heading_deg"),("Body angular rate magnitude (deg/s)","omega_deg_s"))
    ])
    plot(out/"rectangle-motion.svg","Rectangle · calm, constant wind and moderate disturbances",[
        ("Actual ENU (m)",[(name,[r["p"][:2] for r in rows[name][::5]])
                          for name in ("calm","constant","rectangle")],True),
        ("Altitude (m)",compare(("calm","constant","rectangle"),"altitude_m"),False),
        ("Ground-horizontal speed (m/s)",compare(("calm","constant","rectangle"),"ground_speed_mps"),False),
        ("Body angular rate magnitude (deg/s)",compare(("calm","constant","rectangle"),"omega_deg_s"),False),
    ])

    _, gust_rows, _ = read_run(directory, "gust")
    def gust_line(label, field, axis=None):
        return label, [(row["webots_time_s"], row["wind"][field] if axis is None
                       else row["wind"][field][axis]) for row in gust_rows[::3]]

    plot(out/"isolated-gust.svg", "Isolated gust · forcing and response", [
        ("East velocity (m/s)", [gust_line("ambient gust", "gust_enu_mps", 0),
                                 gust_line("filtered advection", "filtered_advection_enu_mps", 0)], False),
        ("Up velocity (m/s)", [gust_line("ambient gust", "gust_enu_mps", 2),
                               gust_line("filtered advection", "filtered_advection_enu_mps", 2),
                               gust_line("ground velocity", "ground_velocity_enu_mps", 2)], False),
        ("Attitude bias (rad)", [gust_line("bank", "bank_bias_rad"),
                                 gust_line("flight path", "flight_path_bias_rad")], False),
    ])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory",type=Path)
    parser.add_argument("--baseline",required=True,type=Path)
    parser.add_argument("--output",required=True,type=Path)
    args = parser.parse_args()
    d = args.directory
    for name,baseline in (("calm","calm-after"),("constant","wind-rectangle")):
        assert (d/f"{name}.jsonl").read_bytes()==(args.baseline/f"{baseline}.jsonl").read_bytes()
    assert (d/"rectangle.jsonl").read_bytes()==(d/"repeat.jsonl").read_bytes()
    first,a,_ = read_run(d,"moderate")
    second,b,_ = read_run(d,"disabled")
    third,c,_ = read_run(d,"seed43")
    assert first["disturbance"] == second["disturbance"]
    forcing = ("mean_wind_enu_mps","gust_enu_mps","turbulence_enu_mps","wind_enu_mps")
    assert all(x["webots_time_s"]==y["webots_time_s"] and all(x["wind"][k]==y["wind"][k] for k in forcing)
               for x,y in zip(a,b))
    assert any(x["webots_position"]!=y["webots_position"] for x,y in zip(a,b))
    assert first["disturbance"]["effective_seed"] != third["disturbance"]["effective_seed"]
    assert any(x["wind"]["turbulence_enu_mps"]!=y["wind"]["turbulence_enu_mps"] and
               x["webots_position"]!=y["webots_position"] for x,y in zip(a,c))
    measurements = {name:flight(d,name) for name in CASES}
    assert measurements["rectangle"]["completed_laps"] == 2
    baselines = {name: json.loads((d/f"{name}.motion.json").read_text())["windows"]["moving_tracking"]
                 for name in ("calm", "constant")}
    args.output.mkdir(parents=True,exist_ok=True)
    (args.output/"runtime-summary.json").write_text(json.dumps(
        {"runs":measurements,"baselines":baselines,"standalone_lattice_statistics":forcing_evidence(),
         "parity":{"calm":True,"constant":True,"seeded_repeat":True}},indent=2,allow_nan=False)+"\n")
    figures(d,args.output)


if __name__=="__main__":
    main()
