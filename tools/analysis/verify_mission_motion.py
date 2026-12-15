#!/usr/bin/env python3
"""Apply existing mission acceptance bounds to A7 common exports."""

import argparse

from itertools import pairwise
import json
from math import acos, atan2, ceil, degrees, dist, hypot, radians, sin
from pathlib import Path
from statistics import fmean

from characterize_mission_motion import read, wrap


def p95(values):
    values = sorted(values)
    return values[ceil(.95*len(values))-1]


def check(common, motion, rows, events):
    fixed = common["experiment"]["platform"] == "fixed_wing"
    window = motion["windows"].get("acceptance")
    if not window:
        return {"applicable": False}
    metrics = window["metrics"]
    rms = lambda key: metrics[key]["rms"]
    maximum = lambda key: metrics[key]["max_abs"]
    kind = motion["kind"]
    target = common["experiment"]["speed"]["target_mps"]
    if kind=="mixed":
        return {"applicable":False,"historical":"A6b.2 mixed-action acceptance retained"}
    active = [r for r in rows if r["phase"]=="moving_tracking"]
    geometry = common["experiment"]["geometry"]
    expected_laps = sum(sec["laps"] for e in geometry["entries"]
                        for sec in e.get("sections",[]) if sec["closed"])
    checks = {"terminal":common["terminal"]["outcome"]=="complete",
              "data_quality":common["quality"]["classification"]=="valid_complete",
              "exactly_once_completion":common["progression"]["event_counts"].get("mission_completed")==1,
              "laps":common["progression"]["completed_lap_events"]==expected_laps,
              "altitude":rms("altitude_error_m") <= .5}
    diagnostics = {}
    if fixed:
        checks.update(cross_track=rms("xte_m")<=3 and maximum("xte_m")<=8,
                      stall=all((r.get("fixed_wing_model") or {}).get("stall_margin_ok") for r in rows),
                      no_model_limit=not any((r.get("fixed_wing_model") or {}).get("limitations") for r in rows),
                      pose_and_clock=all((r.get("model_pose_error_m") or 0)<=1e-5 and
                                         (r.get("model_pose_angle_error_rad") or 0)<=1e-5 and
                                         (r.get("pose_time_error_s") or 0)<=1e-8 for r in rows))
    else:
        authority = common["experiment"]["resolved"]
        accel = authority["effective_horizontal_accel"]
        limit = authority["horizontal_authority"]["tilt_deg"]
        slew = authority["reference_slew_mps2"]
        reference_limit = authority["reference_ceiling_mps"]
        stable = [r for r in active if r["simulation_time_s"]>=active[0]["simulation_time_s"]+15]
        ref = [r["horizontal_reference_diagnostics"] for r in stable]
        raw = [r["horizontal_accel_requested_mps2"] for r in stable]
        def upper_tilt(demand):
            # The independent atan axes give their largest combined tilt when
            # the two body-axis components have equal magnitude.
            limited = min(demand,accel)
            return min(limit,degrees(acos(1/(1+.5*(limited/9.81)**2))))
        rates = [dist(a["limited_enu"],b["limited_enu"])/(y["simulation_time_s"]-x["simulation_time_s"])
                 for (a,b),(x,y) in zip(pairwise(ref),pairwise(stable))]
        cap = [dist(r["reference"]["horizontal_velocity_command_enu_mps"],d["limited_enu"])>1e-6
               for r,d in zip(stable,ref)]
        reserves = {"reference_mps":reference_limit-p95([hypot(*d["pre_limit_enu"]) for d in ref]),
                    "slew_mps2":slew-p95(rates),
                    "cross_correction_mps":1.2-p95([abs(d["cross_track_correction"]) for d in ref]),
                    "accel_mps2":accel-p95(raw),
                    "tilt_deg_conservative":limit-upper_tilt(p95(raw))}
        fractions = {"vector":fmean(d["vector_clipped"] for d in ref),"slew":fmean(cap),
                     "cross":fmean(abs(d["cross_track_correction"])>=1.2-1e-8 for d in ref),
                     "accel":fmean(v>accel for v in raw),
                     "tilt_conservative":fmean(upper_tilt(v)>=limit-1e-8 for v in raw)}
        diagnostics.update(p95_reserves=reserves,limiter_fractions=fractions)
        checks.update(cross_track=rms("xte_m") <= {"straight":.5,"orbit":1,"composite":2}[kind] and
                                 (kind!="composite" or maximum("xte_m")<=5),
                      speed=rms("speed_error_mps")<=.5 and abs(metrics["ground_speed_mps"]["mean"]-target)<=.25,
                      heading=rms("heading_error_deg")<=3,
                      reserve=all(v>=lim for v,lim in zip(reserves.values(),(.08,.195,.15,.25,1.5))),
                      limiters=max(fractions.values())<.01,
                      minimum_settled_s=stable[-1]["simulation_time_s"]-stable[0]["simulation_time_s"]>=10,
                      guard=not any(e["native_kind"]=="overspeed_guard" for e in events))
        if common["experiment"]["heading"]["type"]=="path_tangent":
            angle = metrics["velocity_heading_angle_deg"]
            scored = [r for r in active if r["ground_horizontal_mps"]>=2 and
                      (kind=="composite" or r["simulation_time_s"]>=active[0]["simulation_time_s"]+15)]
            body = [r["errors"]["velocity_heading_error_rad"] for r in scored]
            by = [r["ground_horizontal_mps"]*sin(d) for r,d in zip(scored,body)]
            yaw_sat = fmean(abs(r["reference"]["yaw_rate_command_rad_s"])>=.6-1e-8 for r in stable)
            checks["forward_alignment"] = (angle["rms"]<=5 and angle["p95_abs"]<=10 and
                (fmean(v*v for v in by))**.5<=.4 and fmean(abs(d)<radians(90) for d in body)>=.99
                and metrics["heading_error_deg"]["p95_abs"]<=5 and yaw_sat<.01)
        if kind=="orbit":
            orbit = geometry["entries"][0]["sections"][0]["segments"][0]["geometry"]
            cx,cy=orbit["center"]
            positions = [r["position_enu_m"] for r in rows if r["phase"] in ("acceleration","moving_tracking")]
            angles = [atan2(p[1]-cy,p[0]-cx) for p in positions]
            sweep = degrees(sum(wrap(b-a) for a,b in pairwise(angles)))
            diagnostics["actual_directed_sweep_deg"] = sweep
            checks["directed_laps"] = sweep*(1 if orbit["sweep"]>0 else -1)>=360*expected_laps-10
    return {"applicable":True,"pass":all(checks.values()),"checks":checks,"diagnostics":diagnostics}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("experiment",type=Path)
    args=parser.parse_args()
    d=args.experiment
    result=check(json.loads((d/"common.json").read_text()),json.loads((d/"motion.json").read_text()),
                 list(read(d/"states.jsonl")),list(read(d/"events.jsonl")))
    print(json.dumps(result,indent=2))


if __name__=="__main__":
    main()
