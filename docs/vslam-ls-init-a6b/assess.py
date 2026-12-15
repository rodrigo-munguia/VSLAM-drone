"""Compare the default three-second replay with preserved A6 results."""
import argparse
from bisect import bisect_left
import importlib.util
import json
from math import dist, isfinite
from pathlib import Path
import re

source = Path(__file__).resolve().parents[1]/"vslam-fw-a6b1a"/"assess.py"
spec = importlib.util.spec_from_file_location("comparison", source)
comparison = importlib.util.module_from_spec(spec)
spec.loader.exec_module(comparison)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode1", type=Path)
    parser.add_argument("seven", type=Path)
    parser.add_argument("three", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    runs = {"mode1": args.mode1, "mode2_seven": args.seven, "mode2_three": args.three}
    data = {name: comparison.load(run) for name,run in runs.items()}
    start = max(max(min(x[0]),min(x[1])) for x in data.values())
    end = min(min(max(x[0]),max(x[1])) for x in data.values())
    ticks = sorted(set(range(start,end,8_000_000)) | {6_000_000_000,10_000_000_000,end})
    target = comparison.interpolator(data["mode1"][1])
    result = {"startup_window_s": [start/1e9,end/1e9],
              "shared_autonomous_window_s": [10,end/1e9],
              "three_second_autonomous_window_s": [6,end/1e9]}
    for name,run in runs.items():
        odometry,truth,xy,stats = data[name]
        position = comparison.interpolator({t:r["xyz"] for t,r in odometry.items()})
        velocity = comparison.interpolator({t:r["body_velocity"] for t,r in odometry.items()})
        own_truth = comparison.interpolator(truth)
        assert all(dist(target(t),own_truth(t))<1e-5 for t in ticks)
        assert all(isfinite(v) for r in odometry.values() for v in r["xyz"]+r["body_velocity"])
        stats["first_published_body_velocity_mps"] = odometry[min(odometry)]["body_velocity"]
        stats["startup"] = comparison.metrics([position(t) for t in ticks],[target(t) for t in ticks])
        for epoch in ([10,6] if name=="mode2_three" else [10]):
            begin = epoch*10**9
            selected = [t for t in ticks if t>=begin]
            stats[f"autonomous_from_{epoch}_s"] = comparison.metrics(
                [comparison.subtract(position(t),position(begin)) for t in selected],
                [comparison.subtract(target(t),target(begin)) for t in selected])
        if name != "mode1":
            log = (run/"components.log").read_text()
            handover = next(line for line in log.splitlines() if "Mode2 status event=handover_completed" in line)
            status = dict(re.findall(r'(\w+)=([^ ]+)',handover))
            cutoff = int(status["t_cut_ns"])
            stamp = int(status["t0_ns"])+round(float(status["elapsed_s"])*1e9)
            assert status["aiding"]=="0" and status["ready"]=="1" and status["degraded"]=="0"
            assert int(status["fused"])>0 and int(status["last_fused_ns"])<cutoff and max(xy)<cutoff
            ord_stamps = sorted(odometry)
            i = bisect_left(ord_stamps,stamp)
            a,b = ord_stamps[i-1:i+1]
            stats.update(handover=status,handover_s=stamp/1e9,
                         handover_position_m=position(stamp),handover_body_velocity_mps=velocity(stamp),
                         handover_bracket_s=[a/1e9,b/1e9],position_step_m=dist(position(a),position(b)),
                         velocity_step_mps=dist(velocity(a),velocity(b)),
                         post_cutoff_track_packets=sum(
                             line["kind"]=="tracks" and line["k"]>=cutoff
                             for line in map(json.loads,(run/"events.jsonl").open())))
            if name=="mode2_three":
                assert cutoff==6_000_000_000
                stats["initial_state"] = next(l.split("Historical velocity init ")[1]
                     for l in log.splitlines() if "Historical velocity init" in l)
                with (run/"events.jsonl").open() as stream:
                    stats["queried_default"] = next(r for r in map(json.loads,stream)
                                                         if r["kind"]=="aiding_default")
                assert stats["queried_default"]["duration_s"]==3.0
        result[name] = stats
    args.output.write_text(json.dumps(result,indent=2)+"\n")


if __name__ == "__main__":
    main()
