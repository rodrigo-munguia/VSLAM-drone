#!/usr/bin/env python3
"""Describe calm aircraft-origin motion from A6c exports, without reading native telemetry."""

import argparse
from bisect import bisect_left, bisect_right
from collections import defaultdict
from itertools import pairwise
import json
from math import asin, atan, atan2, ceil, cos, degrees, dist, hypot, isfinite, radians, sin, sqrt, tan
from pathlib import Path
from statistics import fmean, median, pstdev

VERSION = 1
FREQUENCIES = (15, 30, 60)
JOIN_S = 2.0
DIRECTION_FLOOR = 2.0


def read(path):
    with Path(path).open() as stream:
        for line in stream:
            row = json.loads(line)
            if row.get("version") != 1:
                raise ValueError("expected A6c V1 JSONL")
            yield row


def finite_vector(vector, n):
    return (isinstance(vector, (list, tuple)) and len(vector) == n
            and all(type(v) in (float, int) and isfinite(v) for v in vector))


def unit(q):
    if not finite_vector(q, 4) or not (0.99999 <= hypot(*q) <= 1.00001):
        return None
    return tuple(v/hypot(*q) for v in q)


def multiply(a, b):
    x,y,z,w = a
    X,Y,Z,W = b
    return (w*X+x*W+y*Z-z*Y, w*Y-x*Z+y*W+z*X, w*Z+x*Y-y*X+z*W, w*W-x*X-y*Y-z*Z)


def conjugate(q):
    return (-q[0], -q[1], -q[2], q[3])


def relative(a, b):
    q = multiply(conjugate(a), b)
    return tuple(-v for v in q) if q[3] < 0 else q


def rotation_vector(q):
    sine = hypot(*q[:3])
    scale = 2*atan2(sine, q[3])/sine if sine > 1e-12 else 2.0
    return tuple(scale*v for v in q[:3])


def rotate(q, v):
    return multiply(multiply(q, (*v,0.0)),conjugate(q))[:3]


def slerp(a, b, fraction):
    v = rotation_vector(relative(a,b))
    magnitude = hypot(*v)
    if magnitude < 1e-12:
        return a
    half = magnitude*fraction/2
    return multiply(a, (*(sin(half)*x/magnitude for x in v), cos(half)))


def rpy(q):
    x,y,z,w = q
    return (atan2(2*(w*x+y*z), 1-2*(x*x+y*y)),
            asin(max(-1.0,min(1.0,2*(w*y-z*x)))),
            atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))


def wrap(angle):
    return atan2(sin(angle),cos(angle))


def continuous(rows, max_gap):
    """Split a state sequence at absent/invalid ticks, poses or time boundaries."""
    run = []
    for row in rows:
        t = row.get("simulation_time_s")
        valid = (type(t) in (float,int) and isfinite(t)
                 and finite_vector(row.get("position_enu_m"),3)
                 and finite_vector(row.get("velocity_enu_mps"),3)
                 and unit((row.get("orientation") or {}).get("quaternion_xyzw")) is not None)
        if run and (not valid or not 0 < t-run[-1]["simulation_time_s"] <= max_gap
                    or row.get("native_tick") is not None and run[-1].get("native_tick") is not None
                    and row["native_tick"] != run[-1]["native_tick"]+1):
            yield run
            run = []
        if valid:
            run.append(row)
    if run:
        yield run


def slope(previous, center, following, left, right):
    """Derivative of the local quadratic fit at its central time."""
    return tuple((right*(u-a)/left + left*(b-u)/right)/(left+right)
                 for a,u,b in zip(previous,center,following))


def derivatives(run, wide=5):
    ts = [r["simulation_time_s"] for r in run]
    qs = [unit(r["orientation"]["quaternion_xyzw"]) for r in run]
    vs = [r["velocity_enu_mps"] for r in run]
    av_world = []
    result = []
    for i,row in enumerate(run):
        roll,pitch,yaw = rpy(qs[i])
        vx,vy,vz = vs[i]
        ground = hypot(vx,vy)
        course = atan2(vy,vx) if ground >= DIRECTION_FLOOR else None
        model = row.get("fixed_wing_model") or {}
        m = {"time_s": ts[i], "phase": row["phase"], "roll_deg": degrees(roll), "pitch_deg": degrees(pitch),
             "heading_deg": degrees(yaw), "ground_speed_mps": ground, "ground_total_mps": hypot(vx,vy,vz),
             "airspeed_mps": row.get("airspeed_mps"), "vertical_mps": vz, "altitude_m": row["position_enu_m"][2],
             "tilt_deg": degrees(2*asin(min(1.0,hypot(*qs[i][:2])))),
             "xte_m": row["errors"].get("cross_track_m"),
             "altitude_error_m": row["errors"].get("altitude_actual_minus_reference_m"),
             "heading_error_deg": degrees(row["errors"]["heading_error_rad"])
             if row["errors"].get("heading_error_rad") is not None else None,
             "speed_error_mps": row["errors"].get("speed_actual_minus_cruise_mps"),
             "course_deg": degrees(course) if course is not None else None,
             "velocity_heading_angle_deg": degrees(wrap(course-yaw)) if course is not None else None,
             "heading_relative_forward_mps": cos(yaw)*vx+sin(yaw)*vy if course is not None else None,
             "heading_relative_left_mps": -sin(yaw)*vx+cos(yaw)*vy if course is not None else None,
             "bank_deg": degrees(row["wind_axis_bank_rad"]) if row.get("wind_axis_bank_rad") is not None else None,
             "flight_path_deg": degrees(model["flight_path_angle"]) if model.get("flight_path_angle") is not None else None,
             "alpha_deg": degrees(model["alpha"]) if model.get("alpha") is not None else None,
             "stall_ratio": model.get("stall_ratio"), "effective_load": model.get("effective_load"),
             "native_model_limits_active": int(bool(model["limitations"])) if model.get("limitations") is not None else None,
             "native_model_stall_ok": int(model["stall_margin_ok"]) if model.get("stall_margin_ok") is not None else None,
             "model_airspeed_rate_mps2": model.get("airspeed_rate"),
             "model_course_rate_deg_s": degrees(model["air_course_rate"]) if model.get("air_course_rate") is not None else None}
        if 0 < i < len(run)-1:
            av = slope(vs[i-1],vs[i],vs[i+1],ts[i]-ts[i-1],ts[i+1]-ts[i])
            ax,ay,az = av
            y0,y1 = rpy(qs[i-1])[2], rpy(qs[i+1])[2]
            yaw_rate = slope((wrap(y0-yaw),),(0,),(wrap(y1-yaw),),ts[i]-ts[i-1],ts[i+1]-ts[i])[0]
            m.update(accel_e_mps2=ax,accel_n_mps2=ay,accel_up_mps2=az,
                     horizontal_accel_mps2=hypot(ax,ay),accel_mps2=hypot(*av),heading_rate_deg_s=degrees(yaw_rate))
            if course is not None:
                along, cross = (ax*vx+ay*vy)/ground, (ay*vx-ax*vy)/ground
                curvature = cross/(ground*ground)
                m.update(longitudinal_mps2=along,lateral_mps2=cross,actual_curvature_inv_m=curvature,
                         course_rate_deg_s=degrees(cross/ground),
                         actual_turn_radius_m=1/abs(curvature) if abs(curvature) >= .002 else None)
        if wide <= i < len(run)-wide:
            smooth = slope(vs[i-wide],vs[i],vs[i+wide],ts[i]-ts[i-wide],ts[i+wide]-ts[i])
            m["horizontal_accel_wide_mps2"] = hypot(*smooth[:2])
            m["omega_wide_deg_s"] = degrees(hypot(*rotation_vector(relative(qs[i-wide],qs[i+wide])))/(
                ts[i+wide]-ts[i-wide]))
        if i < len(run)-1:
            dt = ts[i+1]-ts[i]
            omega = tuple(x/dt for x in rotation_vector(relative(qs[i],qs[i+1])))
            av_world.append(rotate(qs[i],omega))
            m.update(omega_x_deg_s=degrees(omega[0]),omega_y_deg_s=degrees(omega[1]),omega_z_deg_s=degrees(omega[2]),
                     omega_deg_s=degrees(hypot(*omega)),omega_interval_mid_s=(ts[i]+ts[i+1])/2)
            gyro_z = row.get("gyro_body_z_rad_s")
            if gyro_z is not None:
                m["logged_gyro_z_deg_s"] = degrees(gyro_z)
                m["omega_z_minus_logged_gyro_z_deg_s"] = degrees(omega[2]-gyro_z)
        result.append(m)
    for i,(left,right) in enumerate(pairwise(av_world)):
        dt = result[i+1]["omega_interval_mid_s"]-result[i]["omega_interval_mid_s"]
        result[i+1]["angular_accel_enu_deg_s2_exploratory"] = degrees(dist(left,right)/dt)
    return result


def observation_windows(rows, hz):
    """Independent nonoverlapping pose intervals on a uniform grid within one valid span."""
    times = [r["simulation_time_s"] for r in rows]
    if len(times) < 2:
        return
    def at(t):
        j = min(len(times)-1,bisect_right(times,t))
        i = j-1
        fraction = (t-times[i])/(times[j]-times[i])
        a,b = rows[i],rows[j]
        p = tuple(x+fraction*(y-x) for x,y in zip(a["position_enu_m"],b["position_enu_m"]))
        qa,qb = (unit(r["orientation"]["quaternion_xyzw"]) for r in (a,b))
        return p,slerp(qa,qb,fraction)
    p,q = at(times[0])
    for i in range(1, int((times[-1]-times[0])*hz+1e-10)+1):
        pp,qq = at(min(times[-1],times[0]+i/hz))
        yield {"translation_m":dist(p,pp),"horizontal_m":dist(p[:2],pp[:2]),
               "vertical_absolute_m":abs(pp[2]-p[2]),
               "rotation_deg":degrees(hypot(*rotation_vector(relative(q,qq))))}
        p,q = pp,qq


def statistics(values, circular=False):
    values = [v for v in values if v is not None and isfinite(v)]
    if not values:
        return None
    mean = fmean(values)
    if circular:
        mean = degrees(atan2(fmean(sin(radians(v)) for v in values),fmean(cos(radians(v)) for v in values)))
        values = [degrees(wrap(radians(v-mean))) for v in values]
    ordered = sorted(map(abs,values))
    return {"n":len(values),"mean":mean,"rms":sqrt(fmean(v*v for v in values)),
            "std":pstdev(values),"median":median(values),"p95_abs":ordered[ceil(.95*len(values))-1],
            "p99_abs":ordered[ceil(.99*len(values))-1],"max_abs":ordered[-1],
            **({"circular_dispersion_about_mean":True} if circular else {})}


def shape_map(summary):
    shapes = {}
    for entry in (summary["experiment"].get("geometry") or {}).get("entries", []):
        for section in entry.get("sections", []):
            for seg in section["segments"]:
                g = seg["geometry"]
                curvature = (1/g["radius"] if g["sweep"]>0 else -1/g["radius"]) if seg["primitive"]=="arc" else 0.0
                shapes[seg["id"]] = curvature,seg["source_item_id"],g.get("center")
    return shapes


def label_groups(run, shapes, kind, fixed, tracking_start, tracking_end, valid_hovers, block_start, block_segments):
    ts = [r["simulation_time_s"] for r in run]
    curvatures = [shapes.get(r["progression"].get("segment_id"),(None,None))[0] for r in run]
    joins = [(t,"line_to_arc" if b else "arc_to_line") for t,a,b in zip(ts[1:],curvatures,curvatures[1:])
             if a is not None and b is not None and bool(a)!=bool(b)] if kind=="composite" else []
    join_times = [t for t,_ in joins]
    for i,(t,row,curvature) in enumerate(zip(ts,run,curvatures)):
        phase = row["phase"]
        group = {phase} if phase != "stationary_hold" else {"hover_all_attempts"}
        if phase == "stationary_hold" and (row.get("stationary") or {}).get("gate_valid") and any(
                start <= t < end for start,end in valid_hovers):
            group.add("valid_authored_hover")
        if phase == "acceleration" and (row["progression"].get("block_index") or 0)>0:
            group.add("resumed_acceleration")
        if phase == "moving_tracking":
            block = row["progression"].get("block_index")
            if kind == "mixed":
                if len(block_segments[block]) > 1 or t >= block_start[block]+10:
                    group.add("acceptance")
            elif fixed or kind=="composite" or t>=tracking_start+15:
                group.add("acceptance")
            if kind in ("composite","orbit") and row["progression"].get("laps_completed") is not None:
                group.add(f"lap_{int(row['progression']['laps_completed'])+1}")
            j = bisect_left(join_times,t-JOIN_S)
            if j < len(joins) and joins[j][0] <= t+JOIN_S:
                group.add(joins[j][1])
            elif curvature is not None and (
                    (tracking_start+2 <= t <= tracking_end-1 if fixed else t >= tracking_start+15)
                    if kind!="composite" else t>=tracking_start+(2 if fixed else 15)):
                group.add("settled_curve" if curvature else "settled_straight")
                source = shapes.get(row["progression"].get("segment_id"),(None,None))[1]
                if kind=="inclined" and source:
                    group.add(source)
        yield group, curvature


def characterize(rows, summary, intervals, kind):
    dt = summary["experiment"]["step_s"]
    if not dt or dt <= 0:
        raise ValueError("a verified nominal simulation timestep is required")
    max_gap = 1.5*dt
    tracking = [r["simulation_time_s"] for r in rows if r["phase"]=="moving_tracking"]
    valid_hovers = [(r["start_s"], r["end_s"]) for r in intervals
                    if r["record"]=="valid_hover_interval" and r.get("outcome")=="completed"]
    groups = defaultdict(list)
    times = defaultdict(list)
    spans = defaultdict(list)
    rel = defaultdict(lambda: defaultdict(list))
    display = []
    retained = 0
    shapes = shape_map(summary)
    fixed = summary["experiment"]["platform"] == "fixed_wing"
    block_start, block_segments = {}, defaultdict(set)
    for r in rows:
        block = r["progression"].get("block_index")
        if r["phase"] in ("acceleration", "moving_tracking", "stop_approach"):
            block_start.setdefault(block, r["simulation_time_s"])
        if r["phase"] == "moving_tracking" and r["progression"].get("segment_id"):
            block_segments[block].add(r["progression"]["segment_id"])
    for run in continuous(rows,max_gap):
        retained += len(run)
        derived = derivatives(run)
        pending = {}
        bounds = {}
        for i,(r,m,(labels,curvature)) in enumerate(zip(run,derived,label_groups(
                run,shapes,kind,fixed,min(tracking,default=0),max(tracking,default=0),valid_hovers,block_start,block_segments))):
            for key in tuple(bounds.keys()-labels):
                spans[key].append([run[bounds.pop(key)]["simulation_time_s"],run[i-1]["simulation_time_s"]])
            for key in labels:
                bounds.setdefault(key,i)
            m["authored_curvature_inv_m"] = curvature
            if curvature:
                radius = 1/abs(curvature)
                center = shapes[r["progression"]["segment_id"]][2]
                m["distance_to_authored_center_m"] = dist(r["position_enu_m"][:2],center)
                speed = m["ground_speed_mps"]
                m.update(authored_radius_m=radius,nominal_centripetal_mps2=speed*speed/radius,
                         nominal_course_rate_deg_s=degrees(speed*curvature),
                         nominal_level_bank_deg=-degrees(atan(m["airspeed_mps"]**2*curvature/9.80665))
                         if m["airspeed_mps"] is not None and abs(m["flight_path_deg"] or 0)<.1 else None)
            for key in sorted(labels):
                groups[key].append(m)
                times[key].append(r["simulation_time_s"])
            selected = labels & {"settled_straight","settled_curve","line_to_arc","arc_to_line","moving_tracking",
                                 "valid_authored_hover","heading_preparation","resumed_acceleration"}
            for key in pending.keys()-selected:
                for hz in FREQUENCIES:
                    rel[key][hz].extend(observation_windows(pending[key],hz))
                del pending[key]
            for key in selected:
                pending.setdefault(key,[]).append(r)
            if i%10==0 or i==len(run)-1:
                display.append({"p":r["position_enu_m"],**m,"windows":sorted(labels),
                                "progress_m":r["progression"].get("cumulative_committed_m",
                                                                r["progression"].get("committed_m"))})
        for key,start in bounds.items():
            spans[key].append([run[start]["simulation_time_s"],run[-1]["simulation_time_s"]])
        for key,selected in pending.items():
            for hz in FREQUENCIES:
                rel[key][hz].extend(observation_windows(selected,hz))
    output = {}
    for key,items in groups.items():
        fields = sorted({field for m in items for field in m if field not in ("time_s","phase","omega_interval_mid_s")})
        output[key] = {"sample_count":len(items),"first_s":times[key][0],"last_s":times[key][-1],
                       "duration_s":sum(b-a for a,b in spans[key]),"intervals_s":spans[key],
                       "metrics":{field:statistics([m.get(field) for m in items],
                                                   field in ("heading_deg","course_deg"))
                                  for field in fields},
                       "relative_by_hz":{str(hz):{field:statistics([r[field] for r in values])
                                                  for field in ("translation_m","horizontal_m","vertical_absolute_m","rotation_deg")}
                                         for hz,values in rel[key].items()}}
    return {"version":VERSION,"kind":kind,"nominal_step_s":dt,"max_gap_s":max_gap,
            "states_input":len(rows),"states_retained":retained,"windows":output,
            "trajectory":summary["trajectory"],"terminal":summary["terminal"]},display


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("summary","states","intervals","output"):
        parser.add_argument(f"--{name}",required=True,type=Path)
    parser.add_argument("--series",type=Path)
    parser.add_argument("--kind",choices=("straight","orbit","composite","inclined","mixed"),required=True)
    args = parser.parse_args()
    data, series = characterize(list(read(args.states)),json.loads(args.summary.read_text()),
                               list(read(args.intervals)),args.kind)
    for path,result in ((args.output,data),(args.series,series)):
        if path:
            with path.open("x") as stream:
                json.dump(result,stream,separators=(",",":"),allow_nan=False,sort_keys=True)
                stream.write("\n")


if __name__=="__main__":
    main()
