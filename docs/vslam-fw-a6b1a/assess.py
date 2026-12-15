"""Compare Mode 1 and Mode 2 using the same recorded payload trajectory."""

import argparse
from bisect import bisect_left
import csv
from html import escape
import json
from math import dist, hypot, sqrt
from pathlib import Path
import re
from statistics import mean


def load(run):
    with (run/"events.jsonl").open() as stream:
        rows = list(map(json.loads, stream))
    with (run/"visual.csv").open() as stream:
        visuals = list(csv.DictReader(stream))
    odom = {row["k"]: row for row in rows if row["kind"] == "odom"}
    gt = {row["k"]: row["xyz"] for row in rows if row["kind"] == "aligned"}
    xy = [row["k"] for row in rows if row["kind"] == "synthetic_xy"]
    references = [row for row in rows if row["kind"] == "reference"]
    assert len(references) == 1, references
    return odom, gt, xy, {
        "reference": references[0],
        "enable": next(row for row in rows if row["kind"] == "enable"),
        "accepted_visual_updates": sum(int(r["accepted"]) for r in visuals),
        "peak_features": max(int(r["n_feats"]) for r in visuals),
        "peak_anchors": max(int(r["n_anchors"]) for r in visuals),
        "peak_published_landmarks": max(row["n"] for row in rows if row["kind"] == "landmarks"),
        "post_handover_track_packets": sum(row["k"] >= 10_000_000_000
                                           for row in rows if row["kind"] == "tracks"),
    }


def interpolator(samples):
    ticks = sorted(samples)

    def interpolate(stamp):
        i = bisect_left(ticks, stamp)
        if i < len(ticks) and stamp == ticks[i]:
            return samples[stamp]
        assert 0 < i < len(ticks), stamp
        left, right = ticks[i-1:i+1]
        proportion = (stamp-left)/(right-left)
        return tuple(a+(b-a)*proportion for a,b in zip(samples[left],samples[right]))

    return interpolate


def subtract(a, b):
    return tuple(x-y for x,y in zip(a,b))


def walk(position):
    return sum(dist(a,b) for a,b in zip(position,position[1:]))


def metrics(estimate, truth):
    errors = [subtract(a,b) for a,b in zip(estimate,truth)]
    traveled = walk(truth)
    endpoint = errors[-1]
    return {"horizontal_rmse_m": sqrt(mean(x*x+y*y for x,y,_ in errors)),
            "vertical_rmse_m": sqrt(mean(z*z for _,_,z in errors)),
            "rmse_m": sqrt(mean(sum(v*v for v in e) for e in errors)),
            "endpoint_m": hypot(*endpoint), "endpoint_fraction": hypot(*endpoint)/traveled,
            "along_endpoint_m": endpoint[1], "cross_endpoint_m": endpoint[0],
            "estimated_distance_m": walk(estimate), "truth_distance_m": traveled}


def plot(path, series, enable, cutoff, handover, terminal):
    panels = [
        ("Forward speed (m/s)", "forward"),
        ("Along-track position error (m)", "along"),
        ("Horizontal position error (m)", "horizontal"),
        ("Synthetic XY transmissions", "aiding"),
        ("Relative displacement error since 10 s (m)", "relative"),
    ]
    colors = {"Mode 1":"#00669d", "Mode 2":"#b34522", "Reference":"#4c555f"}
    left, width = 105, 805
    x = lambda t: left+width*t/terminal
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="950" height="875" viewBox="0 0 950 875">',
           '<rect width="950" height="875" fill="white"/>',
           '<g font-family="sans-serif" font-size="13" fill="#17212b">',
           '<text x="105" y="24" font-size="18">Fixed-wing cruise · Mode 2 seven-second XY aiding</text>',
           '<text x="105" y="47">Blue · Mode 1     Orange · Mode 2     Gray · Actual payload speed</text>',
           f'<text x="105" y="67">Enable {enable:.3f} s · cutoff {cutoff:.3f} s · handover {handover:.3f} s</text>']
    for i,(label,key) in enumerate(panels):
        top, height = 95+i*150, 115
        curves = series[key]
        values = [v for data in curves.values() for _,v in data] + [0]
        lo,hi = min(values),max(values)
        if hi == lo:
            hi += 1
        y = lambda v: top+height*(1-(v-lo)/(hi-lo))
        svg.append(f'<text x="{left}" y="{top-5}">{escape(label)}</text>')
        for j in range(4):
            value = lo+(hi-lo)*j/3
            py = y(value)
            svg.append(f'<path d="M{left},{py}h{width}" stroke="#dce2e7"/>'
                       f'<text x="{left-8}" y="{py+4}" text-anchor="end">{value:.1f}</text>')
        for mark in (enable,handover):
            svg.append(f'<path d="M{x(mark)},{top}v{height}" stroke="#687781" stroke-dasharray="4 4"/>')
        for name,data in curves.items():
            ink = colors[name]
            if key == "aiding":
                for t,v in data:
                    svg.append(f'<path d="M{x(t):.1f},{y(0):.1f}V{y(v):.1f}" stroke="{ink}" opacity=".7"/>')
            else:
                points = " ".join(f"{x(t):.1f},{y(v):.1f}" for t,v in data)
                svg.append(f'<polyline points="{points}" fill="none" stroke="{ink}" stroke-width="1.6"/>')
        for t in range(0,int(terminal)+1,5):
            svg.append(f'<text x="{x(t)}" y="{top+height+17}" text-anchor="middle">{t}</text>')
    svg.append('<text x="505" y="863" text-anchor="middle">Simulation time (s)</text></g></svg>')
    path.write_text("\n".join(svg)+"\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode1", type=Path)
    parser.add_argument("mode2", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    one,two = load(args.mode1),load(args.mode2)
    log = (args.mode2/"components.log").read_text()
    status = dict(re.findall(r'(\w+)=([^ ]+)', next(
        line for line in log.splitlines() if "Mode2 status event=handover_completed" in line)))
    enable = int(status["t0_ns"])
    cutoff = int(status["t_cut_ns"])
    handover = enable+round(float(status["elapsed_s"])*1e9)
    assert cutoff-enable == 7_000_000_000
    assert status["ready"] == status["handover_done"] == "1" and status["aiding"] == "0"
    assert int(status["fused"]) > 0 and int(status["last_fused_ns"]) < cutoff
    assert max(two[2]) < cutoff
    start = max(min(one[0]),min(two[0]),min(one[1]),min(two[1]))
    terminal = min(max(one[0]),max(two[0]),max(one[1]),max(two[1]))
    report = {"windows_s": {"startup_inclusive": [start/1e9,terminal/1e9],
                            "autonomous": [cutoff/1e9,terminal/1e9]},
              "handover_s": handover/1e9, "handover": status,
              "synthetic_pre_enable": sum(t<enable for t in two[2]),
              "synthetic_during_aiding": sum(enable<=t<cutoff for t in two[2]),
              "synthetic_post_cutoff": sum(t>=cutoff for t in two[2])}
    series = {key:{} for key in ("forward","along","horizontal","aiding","relative")}
    series["aiding"]["Mode 2"] = [(t/1e9,1) for t in two[2]]
    startup = sorted(set(range(start,terminal,8_000_000))|{cutoff,terminal})
    autonomous = [t for t in startup if t>=cutoff]
    gt_at = interpolator(one[1])
    truth = [gt_at(t) for t in startup]
    relative_truth = [subtract(gt_at(t),gt_at(cutoff)) for t in autonomous]
    speed = walk(truth)/((terminal-start)/1e9)
    series["forward"]["Reference"] = [(start/1e9,speed),(terminal/1e9,speed)]
    for name,(odom,gt,_,info) in (("Mode 1",one),("Mode 2",two)):
        xyz = interpolator({t:r["xyz"] for t,r in odom.items()})
        vel = interpolator({t:r["body_velocity"] for t,r in odom.items()})
        local_truth = interpolator(gt)
        assert all(dist(gt_at(t),local_truth(t))<1e-5 for t in startup)
        estimate = [xyz(t) for t in startup]
        relative_estimate = [subtract(xyz(t),xyz(cutoff)) for t in autonomous]
        bracket = sorted(odom)
        index = bisect_left(bracket,handover)
        before,after = bracket[index-1:index+1]
        info.update(startup=metrics(estimate,truth), autonomous=metrics(relative_estimate,relative_truth),
                    initial_body_velocity=odom[min(odom)]["body_velocity"],
                    body_velocity_at_handover=vel(handover), final_body_velocity=vel(terminal),
                    first_forward_14_s=next((t/1e9 for t in bracket if odom[t]["body_velocity"][0]>=14),None),
                    first_speed_14_s=next((t/1e9 for t in bracket if hypot(*odom[t]["body_velocity"])>=14),None),
                    error_at_10_m=dist(xyz(cutoff),gt_at(cutoff)),
                    error_at_handover_xyz_m=subtract(xyz(handover),gt_at(handover)),
                    handover_bracket={"stamps_s":[before/1e9,after/1e9],
                                      "position_step_m":dist(xyz(before),xyz(after)),
                                      "body_velocity_step_mps":dist(vel(before),vel(after))})
        report[name] = info
        error = [subtract(a,b) for a,b in zip(estimate,truth)]
        series["forward"][name] = [(t/1e9,odom[t]["body_velocity"][0]) for t in bracket]
        series["along"][name] = list(zip((t/1e9 for t in startup),(e[1] for e in error)))[::5]
        series["horizontal"][name] = list(zip((t/1e9 for t in startup),(hypot(*e[:2]) for e in error)))[::5]
        series["relative"][name] = list(zip((t/1e9 for t in autonomous),
                                           (dist(a,b) for a,b in zip(relative_estimate,relative_truth))))[::5]
    (args.output/"validation.json").write_text(json.dumps(report,indent=2)+"\n")
    plot(args.output/"comparison.svg",series,enable/1e9,cutoff/1e9,handover/1e9,terminal/1e9)


if __name__ == "__main__":
    main()
