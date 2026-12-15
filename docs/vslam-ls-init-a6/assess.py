"""Four-mode comparison on one cruise recording and compact SVG diagnostics."""
import argparse
from html import escape
import importlib.util
import json
from math import dist, hypot, sqrt
from pathlib import Path
import re
from statistics import mean

PREVIOUS = Path(__file__).resolve().parents[1]/"vslam-fw-a6b1a"/"assess.py"
spec = importlib.util.spec_from_file_location("aided_assessment", PREVIOUS)
baseline = importlib.util.module_from_spec(spec)
spec.loader.exec_module(baseline)


def render(path, title, panels, x_max, markers=()):
    palette = ["#265d9b","#ba441f","#207557","#8653a4","#333c45"]
    left, width = 96, 805
    x = lambda t: left+width*t/x_max
    height = 85+158*len(panels)
    svg = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 930 {height}">',
           '<rect width="100%" height="100%" fill="white"/>',
           '<g font-family="sans-serif" font-size="12" fill="#17212b">',
           f'<text x="{left}" y="25" font-size="18">{escape(title)}</text>']
    if markers:
        svg.append('<text x="96" y="46">Enable 3.000 s · autonomous epoch / cutoff 10.000 s · E3 handover 10.011 s</text>')
    for index,(label,curves) in enumerate(panels):
        top = 76+158*index
        values = [y for curve in curves.values() for _,y in curve]+[0.0]
        lo,hi = min(values),max(values)
        hi = hi if hi>lo else lo+1
        y = lambda v: top+113*(hi-v)/(hi-lo)
        svg.append(f'<text x="{left}" y="{top-6}">{escape(label)}</text>')
        for legend_index,name in enumerate(curves):
            svg.append(f'<text x="{left+335+95*legend_index}" y="{top-6}" fill="{palette[legend_index]}">{escape(name)}</text>')
        for fraction in (0,.33,.66,1):
            value = lo+(hi-lo)*fraction
            yy = y(value)
            svg.append(f'<path d="M{left},{yy:.1f}h{width}" stroke="#e0e4e9"/>'
                       f'<text x="{left-7}" y="{yy+4:.1f}" text-anchor="end">{value:.2f}</text>')
        for t in markers:
            svg.append(f'<path d="M{x(t):.1f},{top}v113" stroke="#657788" stroke-dasharray="3 4"/>')
        for color,curve in zip(palette,curves.values()):
            points = " ".join(f"{x(t):.1f},{y(v):.1f}" for t,v in curve)
            svg.append(f'<polyline fill="none" stroke="{color}" stroke-width="1.6" points="{points}"/>')
            if len(curve) <= 4:
                for t,v in curve:
                    svg.append(f'<circle cx="{x(t):.1f}" cy="{y(v):.1f}" r="3" fill="{color}"/>')
        ticks = range(0,int(x_max)+1,5) if x_max>10 else range(int(x_max)+1)
        for t in ticks:
            svg.append(f'<text x="{x(t):.1f}" y="{top+130}" text-anchor="middle">{t}</text>')
    svg.append('</g></svg>')
    path.write_text("\n".join(svg)+"\n")


def handover(run):
    log = (run/"components.log").read_text()
    return dict(re.findall(r'(\w+)=([^ ]+)',next(line for line in log.splitlines()
                 if "Mode2 status event=handover_completed" in line)))


def true_body_velocity(native):
    with native.open() as stream:
        next(stream)
        first, second = json.loads(next(stream)),json.loads(next(stream))
    a,b = [row["payload"]["actual"]["ahrs"] for row in (first,second)]
    velocity = [(x-y)/.008 for x,y in zip(b["position_m"],a["position_m"])]
    x,y,z,w = a["quaternion_xyzw"]
    basis = [(1-2*(y*y+z*z),2*(x*y+w*z),2*(x*z-w*y)),
             (2*(x*y-w*z),1-2*(x*x+z*z),2*(y*z+w*x)),
             (2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y))]
    return velocity, [sum(a*b for a,b in zip(axis,velocity)) for axis in basis]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs=4, metavar="RUN")
    parser.add_argument("--native",type=Path,default=Path(".fw-a6b0-data/cruise.jsonl"))
    parser.add_argument("--output",type=Path,default=Path(__file__).parent)
    args = parser.parse_args()
    data = [baseline.load(run) for run in args.runs]
    start = max(max(min(odom),min(gt)) for odom,gt,_,_ in data)
    end = min(min(max(odom),max(gt)) for odom,gt,_,_ in data)
    cutoff = 10_000_000_000
    ticks = sorted(set(range(start,end,8_000_000))|{cutoff,end})
    autonomous = [t for t in ticks if t>=cutoff]
    gt_at = baseline.interpolator(data[0][1])
    truth = [gt_at(t) for t in ticks]
    relative_truth = [baseline.subtract(gt_at(t),gt_at(cutoff)) for t in autonomous]
    truth_enu, truth_body = true_body_velocity(args.native)
    report = {"common_window_s":[start/1e9,end/1e9],"autonomous_epoch_s":10,
              "payload_truth_enu_velocity_mps":truth_enu,"payload_truth_public_body_velocity_mps":truth_body}
    forward,along,horizontal,relative,initial = {},{},{},{},{}
    for index,(run,(odom,gt,xy,info)) in enumerate(zip(args.runs,data)):
        tag = f"E{index}"
        with (run/"events.jsonl").open() as stream:
            info["first_matched_feature_stamp_s"] = next(
                (event["k"]/1e9 for event in map(json.loads,stream)
                 if event["kind"] == "tracks" and event["features"]+event["anchors"] > 0), None)
        xyz = baseline.interpolator({t:r["xyz"] for t,r in odom.items()})
        vel = baseline.interpolator({t:r["body_velocity"] for t,r in odom.items()})
        own_truth = baseline.interpolator(gt)
        assert all(dist(gt_at(t),own_truth(t))<1e-5 for t in ticks)
        estimate = [xyz(t) for t in ticks]
        after = [baseline.subtract(xyz(t),xyz(cutoff)) for t in autonomous]
        velocity_at_init = [0.0,0.0,0.0]
        if index in (1,3):
            short_log = run.with_name(run.name+"-state")/"components.log"
            line = next(l for l in short_log.read_text().splitlines() if "Historical velocity init" in l)
            match = re.search(r'public_body_mps=\(([^)]+)',line)
            velocity_at_init = list(map(float,match[1].split(",")))
            info["initial_diagnostic"] = line.split("Historical velocity init ",1)[1]
            assert "source=historical_external_xy" in line
        if index in (2,3):
            status = handover(run)
            assert int(status["fused"])>0 and int(status["last_fused_ns"])<cutoff
            assert int(status["t_cut_ns"])==cutoff and max(xy)<cutoff
            event_time = int(status["t0_ns"])+round(float(status["elapsed_s"])*1e9)
            odo_times = sorted(odom)
            nearest = baseline.bisect_left(odo_times,event_time)
            before,after_stamp = odo_times[nearest-1:nearest+1]
            info.update(handover=status,handover_s=event_time/1e9,
                        position_step_m=dist(xyz(before),xyz(after_stamp)),
                        velocity_step_mps=dist(vel(before),vel(after_stamp)))
        else:
            assert not xy or max(xy)<3_000_000_000
            assert "Mode2 status" not in (run/"components.log").read_text()
        initialization_errors = [dist(velocity_at_init,truth_body)]
        initialization_errors.extend(dist(vel(t),truth_body) for t in ticks if t<=cutoff)
        info.update(startup=baseline.metrics(estimate,truth),
                    autonomous=baseline.metrics(after,relative_truth),
                    absolute_at_10_m=dist(xyz(cutoff),gt_at(cutoff)),
                    initial_body_velocity_mps=velocity_at_init,
                    initial_velocity_error_mps=initialization_errors[0],
                    initialization_velocity_rmse_mps=sqrt(mean(e*e for e in initialization_errors)),
                    initialization_max_velocity_error_mps=max(initialization_errors),
                    velocity_error_at_10_mps=dist(vel(cutoff),truth_body),
                    autonomous_velocity_rmse_mps=sqrt(mean(dist(vel(t),truth_body)**2 for t in autonomous)),
                    final_body_velocity_mps=vel(end),
                    synthetic_xy_count=len(xy))
        report[tag] = info
        initial[tag] = [(3.0,velocity_at_init[0])]
        forward[tag] = [(3.0,velocity_at_init[0])]+[(t/1e9,r["body_velocity"][0]) for t,r in sorted(odom.items())]
        along[tag] = [(t/1e9,xyz(t)[1]-gt_at(t)[1]) for t in ticks[::8]]
        horizontal[tag] = [(t/1e9,hypot(*baseline.subtract(xyz(t),gt_at(t))[:2])) for t in ticks[::8]]
        relative[tag] = [(t/1e9,dist(a,b)) for t,a,b in list(zip(autonomous,after,relative_truth))[::8]]
    forward["Actual payload"] = [(3,truth_body[0]),(end/1e9,truth_body[0])]
    (args.output/"validation.json").write_text(json.dumps(report,indent=2)+"\n")
    render(args.output/"estimator.svg","Matched cruise · simulation seconds",
           [("Initialized forward velocity (m/s)",initial),("Forward velocity (m/s)",forward),
            ("Along-track position error (m)",along),("Horizontal position error (m)",horizontal),
            ("Relative displacement error from 10 s (m)",relative)],
           end/1e9, (3,10,report["E3"]["handover_s"]))
    study = json.loads((args.output/"regression.json").read_text())
    white = study["white"]
    def noise_curve(sigma):
        return [(r["window_s"],r["horizontal_rmse_mps"]) for r in white
                if r["sigma_m"]==sigma and r["hz"]==10 and r["weighting"]=="uniform"]
    render(args.output/"regression.svg","Regression sensitivity · history duration in seconds",
           [("Horizontal slope RMSE (m/s), 10 Hz", {f"{s} m noise":noise_curve(s) for s in (.2,.5,1,2)}),
            ("Terminal velocity error (m/s)",{tag:[(r["window_s"],r["horizontal_rmse_mps"])
                 for r in study["motions"][tag] if r["weighting"]=="uniform"]
                 for tag in ("acceleration","turn","start","stop")})],3)


if __name__ == "__main__":
    main()
