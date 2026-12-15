#!/usr/bin/env python3
"""Publish compact A7 ledger, statistics and figures from characterized runs."""

import argparse
from html import escape
import json
from math import cos, radians, sin
from pathlib import Path

from validate_mission_a4a import plot

HISTORICAL = {"rectangle-fixed", "rectangle-tangent", "rectangle-fw15", "r30-right-tangent",
              "inclined", "mixed", "mixed-repeat", "multi", "reversal"}
RECTANGLE = ("rectangle-fixed","rectangle-tangent","rectangle-fw15")
TRACK = ("track-fixed","track-tangent","track-fw15")
NORTH = ("north-fixed","north-tangent","north-fw15")
LABELS = ("MC fixed 5 m/s", "MC tangent 5 m/s", "FW air 15 m/s")


def arrows(path, groups):
    colors = ("#087e8b","#c64c22","#6246a8")
    points = [r["p"] for rows in groups for r in rows]
    x,y = zip(*(p[:2] for p in points))
    scale = min(680/(max(x)-min(x)),390/(max(y)-min(y)))
    cx,cy = (max(x)+min(x))/2,(max(y)+min(y))/2
    def xy(p):
        return 400+(p[0]-cx)*scale,255-(p[1]-cy)*scale
    parts = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 800 520">',
             '<rect width="800" height="520" fill="white"/>',
             '<g font-family="sans-serif" fill="#203142"><text x="20" y="32" font-size="20">Rectangle · body heading over actual ENU path</text>']
    for index,(label,rows) in enumerate(zip(LABELS,groups)):
        color = colors[index]
        samples=rows[::max(1,len(rows)//500)]
        coords=" ".join("%.2f,%.2f"%xy(r["p"]) for r in samples)
        parts.append(f'<polyline points="{coords}" fill="none" stroke="{color}" stroke-width="1.4"/>')
        # One lap, offset stations by behavior so overlapping trajectories remain legible.
        focus = rows[:len(rows)//2]
        spacing = max(1,len(focus)//13)
        for row in focus[index*spacing//3::spacing]:
            x0,y0 = xy(row["p"])
            a = radians(row["heading_deg"])
            def end(length,angle):
                return x0+length*cos(angle),y0-length*sin(angle)
            tip=end(21,a)
            for wing in (-.32,.32):
                wx,wy=end(14,a+wing)
                parts.append(f'<polyline points="{x0:.1f},{y0:.1f} {tip[0]:.1f},{tip[1]:.1f} '
                             f'{wx:.1f},{wy:.1f}" fill="none" stroke="{color}" stroke-width="1.6"/>')
        parts.append(f'<text x="{25+225*index}" y="490" fill="{color}">{escape(label)}</text>')
    parts.append('<text x="25" y="512" font-size="11">East on X and north on Y · common scale</text></g></svg>')
    path.write_text("\n".join(parts))


def timeline(rows,field,label):
    return label, [(r["time_s"],r[field]) for r in rows if r.get(field) is not None]


def windows(rows,group):
    return [r for r in rows if group in r["windows"]]


def first_span(rows, group):
    first = []
    for row in rows:
        if group in row["windows"]:
            first.append(row)
        elif first:
            break
    return first


def figures(out,series,motion):
    out.mkdir(parents=True,exist_ok=True)
    for names,filename,title in (
            (RECTANGLE,"rectangle","Common rounded rectangle"),
            (TRACK,"racetrack","Common racetrack")):
        group = [series[k] for k in names]
        plot(out/f"{filename}.svg",title,[
            ("Actual ENU (m). East horizontal · north vertical",
             [(label,[r["p"][:2] for r in rows]) for label,rows in zip(LABELS,group)], True),
            ("Ground-horizontal speed (m/s) · simulation seconds",
             [timeline(rows,"ground_speed_mps",label) for label,rows in zip(LABELS,group)],False),
            ("World-up altitude (m) · simulation seconds",
             [timeline(rows,"altitude_m",label) for label,rows in zip(LABELS,group)],False),
        ])
    arrows(out/"heading-arrows.svg",[windows(series[k],"moving_tracking") for k in RECTANGLE])
    north=[series[k] for k in NORTH]
    plot(out/"straight-attitude.svg","Common straight · actual simulator or committed model attitude",[
        (title,[timeline(rows,field,label) for label,rows in zip(LABELS,north)],False)
        for title,field in (("Roll (deg)","roll_deg"),("Pitch (deg)","pitch_deg"),("Aircraft heading (deg)","heading_deg"),
                            ("Vertical velocity (m/s)","vertical_mps"),("Horizontal acceleration (m/s²)","horizontal_accel_mps2"),
                            ("Relative-rotation angular velocity (deg/s)","omega_deg_s"))
    ])
    turn=[series[k] for k in RECTANGLE]
    panels=[]
    for transition in ("line_to_arc","arc_to_line"):
        data=[]
        for label,rows in zip(LABELS,turn):
            selected=windows(rows,transition)
            first=selected[0]["time_s"]
            data.append((label,[(r["time_s"]-first,r["horizontal_accel_mps2"])
                                for r in selected if r["time_s"]-first<=4.2 and "horizontal_accel_mps2" in r]))
        panels.append((transition.replace("_"," ").capitalize()+" · horizontal acceleration (m/s²)",data,False))
    panels += [
        ("Whole path · relative-rotation angular velocity (deg/s)",
         [timeline(rows,"omega_deg_s",label) for label,rows in zip(LABELS,turn)],False),
        ("First settled curve · horizontal acceleration (m/s²) · simulation seconds",
         [timeline(first_span(rows,"settled_curve"),"horizontal_accel_mps2",label) for label,rows in zip(LABELS,turn)],False),
    ]
    plot(out/"moving-joins.svg","Rectangle · joins aligned to first retained sample of each transition",panels)
    turn_names=("r65-fw15","r65-fw20","r160-fw25")
    def turn_points(key):
        return [(speed, motion[name]["windows"]["settled_curve"]["metrics"][key]["mean"])
                for speed,name in zip((15,20,25),turn_names)]
    plot(out/"fw-turns.svg","Fixed-wing turning · 15/20 m/s at R65, 25 m/s at R160",[
        ("Wind-axis bank (deg) versus airspeed (m/s)",
         [("Model bank",turn_points("bank_deg")),("Level analytic",turn_points("nominal_level_bank_deg"))],False),
        ("Course rate (deg/s) versus airspeed (m/s)",
         [("Derived ENU",turn_points("course_rate_deg_s")),("Level analytic",turn_points("nominal_course_rate_deg_s"))],False),
        ("Lateral acceleration (m/s²) versus airspeed (m/s)",
         [("Derived ENU",turn_points("lateral_mps2")),("Level analytic",turn_points("nominal_centripetal_mps2"))],False),
    ])
    def frequency(rows,field):
        return [(hz,rows["relative_by_hz"][str(hz)][field]["p95_abs"]) for hz in (15,30,60)]
    plot(out/"observation-motion.svg","Rectangle · aircraft-origin motion per analytical interval",[
        (f"{label} · absolute p95 versus observation frequency (Hz)",
         [(name,frequency(motion[k]["windows"]["settled_curve"],field)) for name,k in zip(LABELS,RECTANGLE)],False)
        for label,field in (("Translation (m)","translation_m"),("Relative rotation (deg)","rotation_deg"),
                            ("Vertical displacement (m)","vertical_absolute_m"))
    ])
    mixed=series["mixed"]
    plot(out/"mixed-transients.svg","Tangent mixed action · actual motion across hover and resumption",[
        ("Ground speed (m/s)",[timeline(mixed,"ground_speed_mps","Aircraft")],False),
        ("Horizontal acceleration (m/s²)",
         [timeline(mixed,"horizontal_accel_mps2","16 ms stencil"),timeline(mixed,"horizontal_accel_wide_mps2","80 ms stencil")],False),
        ("Body rotation magnitude (deg/s)",[timeline(mixed,"omega_deg_s","SO(3) interval")],False),
        ("Valid hover gate and heading preparation (flags)",[
            ("Authored hover",[(r["time_s"],int("valid_authored_hover" in r["windows"])) for r in mixed]),
            ("Heading prep",[(r["time_s"],int(r["phase"]=="heading_preparation")) for r in mixed])],False),
        ("World-up altitude (m)",[timeline(mixed,"altitude_m","GPS state")],False),
    ])


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("results",type=Path)
    parser.add_argument("destination",type=Path)
    args=parser.parse_args()
    motion,series,ledger={},{},{}
    for folder in sorted(p for p in args.results.iterdir() if p.is_dir()):
        name=folder.name
        m=json.loads((folder/"motion.json").read_text())
        s=json.loads((folder/"common.json").read_text())
        acceptance=json.loads((folder/"acceptance.json").read_text())
        motion[name]=m
        if name in (*RECTANGLE,*TRACK,*NORTH,"mixed"):
            series[name]=json.loads((folder/"series.json").read_text())
        e=s["experiment"]
        ledger[name] = {key:e.get(key) for key in ("platform","adapter","heading","mission_id","profile_id",
            "input_hashes","frame","speed","configuration","environment","environment_sha256","native_log",
            "native_log_sha256","manifest","invocation","source_revision","pacing","render","step_s")}
        ledger[name].update(resolved={k:e["resolved"].get(k) for k in ("horizontal_authority",
            "effective_horizontal_accel","reference_slew_mps2","tangent_yaw_feedforward",
            "aircraft","guidance_settings") if k in e["resolved"]},
            status=s["terminal"]["outcome"], quality=s["quality"]["classification"],
            source="historical" if name in HISTORICAL else "fresh_A7",
            environment_note=("Audited earth_aerial.wbt, hash verified from native metadata; path not logged"
                              if e.get("environment") is None else None),
            common_result_version=s["version"],motion_analysis_version=m["version"],
            native_step_s=m["nominal_step_s"],max_derivative_gap_s=m["max_gap_s"],
            derivative_settings={"linear":"unequal-time centered quadratic derivative",
                                 "angular":"body relative SO(3) interval log",
                                 "sensitivity_stencil_samples_half_width":5,
                                 "angular_acceleration":"exploratory derivative of ENU rate"},
            observation_settings={"frequency_hz":[15,30,60],
                                  "position_interpolation":"linear","rotation_interpolation":"shortest-arc SLERP",
                                  "grid_origin":"start of each eligible contiguous segment"},
            analysis_windows={k:{"sample_count":v["sample_count"],"duration_s":v["duration_s"],
                                 "intervals_s":v["intervals_s"]} for k,v in m["windows"].items()},
            acceptance=acceptance)
    args.destination.mkdir(parents=True,exist_ok=True)
    for filename,value in (("experiment-ledger.json",ledger),("motion-summary.json",motion)):
        (args.destination/filename).write_text(json.dumps(value,separators=(",",":"),sort_keys=True,allow_nan=False)+"\n")
    figures(args.destination/"plots",series,motion)


if __name__=="__main__":
    main()
