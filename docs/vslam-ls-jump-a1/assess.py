"""Trace yaw boundaries and compare the persisted pre/post-fix estimator runs."""

import csv
import importlib.util
from itertools import pairwise
import json
from math import degrees, dist, hypot, isfinite, pi, remainder
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"tools/analysis"))
from characterize_mission_motion import rpy
from validate_mission_a4a import plot

previous = ROOT/"docs/vslam-fw-a6b1a/assess.py"
spec = importlib.util.spec_from_file_location("assessment", previous)
prior = importlib.util.module_from_spec(spec)
spec.loader.exec_module(prior)

NSEC = 10**9
EVENTS = {"rigid":(31.619,110.667),"stabilized":(31.611,110.675)}
DATA = ROOT/".ls-jump-a1-data"
ORIGINAL = ROOT/".fw-a6-final-data"


def events(path):
    with path.open() as stream:
        yield from map(json.loads,stream)


def native(tag):
    history = [[] for _ in EVENTS[tag]]
    crossings, zero_crossings, sign_flips, attitude = [],[],[],{}
    last_yaw, last_q = None,None
    heading = 0.0
    for row in events(ORIGINAL/tag/"flight.jsonl"):
        if row["record"]!="mission_tick":
            continue
        t = row["webots_time_s"]
        payload = row["payload"]["actual"]["ahrs"]
        q = payload["quaternion_xyzw"]
        roll,pitch,yaw = rpy(q)
        if last_yaw is None:
            heading = yaw
        else:
            raw = yaw-last_yaw
            heading += remainder(raw,2*pi)
            if abs(raw)>pi:
                crossings.append(t)
            elif yaw*last_yaw<0:
                zero_crossings.append(t)
            if sum(a*b for a,b in zip(last_q,q))<0:
                sign_flips.append(t)
        last_yaw,last_q = yaw,q
        sensors = row.get("sensors",{})
        if "ahrs" in sensors:
            measurement = sensors["ahrs"]
            roll_a,pitch_a,yaw_a = rpy(measurement["quaternion_xyzw"])
            attitude[round(measurement["measurement_time_s"]*1000)] = [roll_a,-pitch_a,-yaw_a]
        for data,target in zip(history,EVENTS[tag]):
            if abs(t-target)<=2:
                progress = row["guidance"]["progress"]
                data.append(dict(t=t, aircraft_position=row["webots_position"],
                                 payload_position=payload["position_m"],quaternion=q,
                                 enu_rpy_rad=[roll,pitch,yaw],unwrapped_heading_rad=heading,
                                 lap=progress["lap"]+1, segment=progress["segment"],
                                 samples={key:sensors[key] for key in ("ahrs","camera","laser") if key in sensors}))
    return history,attitude,dict(pi_crossings_s=crossings,zero_crossings_s=zero_crossings,
                                 quaternion_sign_flips_s=sign_flips)


def steps(odom, truth):
    sample = prior.interpolator(truth)
    candidates = []
    start, end = min(truth), max(truth)
    for left,right in pairwise(sorted(odom)):
        if left<start or right>end:
            continue
        candidates.append(dict(t=right/NSEC,dt=(right-left)/NSEC,
                               estimate_m=dist(odom[left]["xyz"],odom[right]["xyz"]),
                               truth_m=dist(sample(left),sample(right))))
    return sorted(candidates,key=lambda row:row["estimate_m"]-row["truth_m"],reverse=True)


def summarize_attitudes(path):
    with path.open() as stream:
        trace = list(csv.DictReader(stream))
    x = lambda row,name: float(row[name])
    return dict(count=len(trace), max_raw_innovation_rad=max(
        hypot(*(x(r,f"raw_{key}") for key in ("roll","pitch","yaw"))) for r in trace),
        max_used_innovation_rad=max(
        hypot(*(x(r,f"used_{key}") for key in ("roll","pitch","yaw"))) for r in trace),
        largest_ahrs_position_correction_m=max(hypot(*(x(r,key) for key in ("dx","dy","dz"))) for r in trace))


def baseline_operation(actual):
    before = {}
    operations = []
    with (DATA/"baseline-state.csv").open() as stream:
        for row in csv.DictReader(stream):
            timestamp = int(row["meas_time_ms"])
            key = row["stage"],timestamp
            if row["phase"]=="before":
                before[key] = row
            elif key in before:
                previous = before.pop(key)
                result = {"measurement_s": timestamp/1000, "operation":row["stage"],
                          "correction_m":hypot(*(float(row[key]) for key in ("dx","dy","dz"))),
                          "before":previous,"after":row}
                if row["stage"]=="AHRS" and timestamp in actual:
                    measured = actual[timestamp]
                    result["measured_rpy_rad"] = measured
                    result["raw_innovation_rad"] = [a-float(previous[key]) for a,key in
                                                     zip(measured,("phi","theta","psi"))]
                operations.append(result)
    largest = max(operations,key=lambda row:row["correction_m"])
    return dict(largest_position_operation=largest,
                max_raw_innovation_rad=max(hypot(*r["raw_innovation_rad"])
                        for r in operations if "raw_innovation_rad" in r),
                max_ahrs_correction_m=max(r["correction_m"]
                        for r in operations if r["operation"]=="AHRS"),
                event_operations=[r for r in operations if 31.58<=r["measurement_s"]<=31.66])



def compare_cruise():
    runs = {"original":ROOT/".ls-init-a6b-data/default-three","corrected":DATA/"cruise"}
    traces = {name:prior.load(run) for name,run in runs.items()}
    begin = max(max(min(odom),min(gt)) for odom,gt,_,_ in traces.values())
    end = min(min(max(odom),max(gt)) for odom,gt,_,_ in traces.values())
    ticks = list(range(begin,end,32_000_000))+[end]
    output = dict(window_s=[begin/NSEC,end/NSEC])
    for name,(odom,gt,_,stats) in traces.items():
        state = prior.interpolator({t:r["xyz"] for t,r in odom.items()})
        actual = prior.interpolator(gt)
        data = [state(t) for t in ticks]
        truth = [actual(t) for t in ticks]
        stats["position"] = prior.metrics(data,truth)
        stats["largest_estimate_step"] = max(steps(odom,gt),key=lambda row:row["estimate_m"])
        output[name] = stats
    return output

def assess(out):
    report, diagnostics = {"experiments":{}},{}
    panels = []
    yaw_panels = []
    for tag,targets in EVENTS.items():
        neighborhoods, actual, boundaries = native(tag)
        diagnostics[tag] = []
        old = prior.load(ORIGINAL/tag/"estimator")
        corrected = prior.load(DATA/tag)
        max_start = max(max(min(o),min(g)) for o,g,_,_ in (old,corrected))
        min_end = min(min(max(o),max(g)) for o,g,_,_ in (old,corrected))
        cutoff = 7*NSEC
        ticks = sorted(set(range(max_start,min_end,32_000_000))|{cutoff,min_end})
        error_curves = []
        result = {"attitude_boundaries":boundaries,
                  "window_s":[max_start/NSEC,min_end/NSEC],
                  "autonomous_window_s":[7,min_end/NSEC]}
        for label,(odom, truth, _,stats) in (("original",old),("corrected",corrected)):
            state = prior.interpolator({t:r["xyz"] for t,r in odom.items()})
            gt = prior.interpolator(truth)
            targets_enu = [gt(t) for t in ticks]
            estimate_enu = [state(t) for t in ticks]
            assert all(isfinite(x) for r in odom.values() for x in r["xyz"]+r["body_velocity"])
            auto = [t for t in ticks if t>=cutoff]
            relative = lambda f: [prior.subtract(f(t),f(cutoff)) for t in auto]
            ranked = steps(odom,truth)
            stats.update(startup=prior.metrics(estimate_enu,targets_enu),
                         autonomous=prior.metrics(relative(state),relative(gt)),
                         largest_estimate_step=max(ranked,key=lambda r:r["estimate_m"]),
                         max_excess_step=ranked[0],
                         steps_at_least_5m=[r for r in ranked if r["estimate_m"]>=5],
                         event_maxima=[max((r for r in ranked if abs(r["t"]-t)<=2),
                                           key=lambda r:r["estimate_m"]) for t in targets])
            for section in ("startup","autonomous"):
                stats[section]["east_endpoint_m"] = stats[section].pop("cross_endpoint_m")
                stats[section]["north_endpoint_m"] = stats[section].pop("along_endpoint_m")
            run = ORIGINAL/tag/"estimator" if label=="original" else DATA/tag
            stamps = [r["k"] for r in events(run/"events.jsonl")
                      if r["kind"]=="tracks" and r["features"]+r["anchors"]>0]
            stats["largest_tracking_gap_s"] = max(b-a for a,b in pairwise(stamps))/NSEC
            if label=="corrected":
                trace = "stabilized-flight-attitude.csv" if tag == "stabilized" else "rigid-state.csv.attitude.csv"
                stats["attitude"] = summarize_attitudes(DATA/trace)
                log = (run/"components.log").read_text()
                stats["handover"] = next(l.split("Mode2 status ")[1] for l in log.splitlines()
                                           if "event=handover_completed" in l)
                stats["numerical_failure_messages"] = [l for l in log.splitlines()
                    if any(s in l.lower() for s in ("nonfinite","non-finite","numerical failure","singular"))]
            result[label] = stats
            trace = [(t/NSEC,dist(a,b)) for t,a,b in zip(ticks,estimate_enu,targets_enu)]
            with (DATA/f"{tag}-{label}-errors.json").open("w") as stream:
                json.dump(trace,stream)
            error_curves.append((label,trace))
        for target,samples in zip(targets,neighborhoods):
            record = dict(original_event_time_s=target,native=samples,
                          nearest_pi_crossing_s=min(boundaries["pi_crossings_s"],key=lambda t:abs(t-target)))
            for label,(odom,_,_,_) in (("original",old),("corrected",corrected)):
                run = ORIGINAL/tag/"estimator" if label=="original" else DATA/tag
                record[label] = [r for r in events(run/"events.jsonl")
                                 if r["kind"] in ("odom","landmarks","tracks") and abs(r["k"]/NSEC-target)<=2]
            diagnostics[tag].append(record)
            yaw_panels.append((f"{tag}, {target:.3f} s · native ENU yaw (deg)",
                [("principal yaw",[(r["t"],degrees(r["enu_rpy_rad"][2])) for r in samples]),
                 ("unwrapped yaw",[(r["t"],degrees(r["unwrapped_heading_rad"])) for r in samples])],False))
            panels.append((f"{tag}, {target:.3f} s · absolute position error (m)",
                           [(label,[p for p in trace if abs(p[0]-target)<=2]) for label,trace in error_curves],
                           False))
        report["experiments"][tag] = result
        if tag=="stabilized":
            report["baseline_focused_replay"] = baseline_operation(actual)
    if (DATA/"complete").is_file():
        report["straight_cruise"] = compare_cruise()
    (DATA/"event-neighborhoods.json").write_text(json.dumps(diagnostics)+"\n")
    (out/"validation.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    plot(out/"jump-windows.svg","Time-matched position error around the four original jumps",panels)
    plot(out/"attitude-boundaries.svg","Principal yaw and continuous physical heading",yaw_panels)


if __name__=="__main__":
    assess(Path(__file__).resolve().parent)
