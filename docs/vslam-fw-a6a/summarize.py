"""Summarize receipt, visual updates and epoch-registered trajectory error."""

import argparse
from bisect import bisect_left
from collections import Counter
import csv
import json
from math import dist
from pathlib import Path
from statistics import mean


def summarize(run):
    with (run/"events.jsonl").open() as log:
        rows = list(map(json.loads,log))
    truth = {r["k"]: r["xyz"] for r in rows if r["kind"] == "aligned"}
    times = sorted(truth)
    odometry = [r for r in rows if r["kind"] == "odom"]
    error = []
    for row in odometry:
        k = row["k"]
        i = bisect_left(times,k)
        if i == 0 or i == len(times):
            continue
        left,right = times[i-1:i+1]
        alpha = (k-left)/(right-left)
        target = [a+(b-a)*alpha for a,b in zip(truth[left],truth[right])]
        error.append(dist(target,row["xyz"]))
    profile = run/"visual.csv"
    with profile.open() as log:
        visual = list(csv.DictReader(log))
    return {
        "received": dict(Counter(r["kind"] for r in rows)),
        "enable": [r for r in rows if r["kind"] == "enable"],
        "reference": [r for r in rows if r["kind"] == "reference"],
        "odometry_stamp_span_s": [odometry[0]["k"]/1e9, odometry[-1]["k"]/1e9] if odometry else [],
        "interpolated_error_pairs": len(error),
        "trajectory_rmse_m": mean(e*e for e in error)**.5 if error else None,
        "trajectory_max_m": max(error, default=None),
        "trajectory_final_m": error[-1] if error else None,
        "visual_frames": len(visual),
        "visual_updates_accepted": sum(int(r["accepted"]) for r in visual),
        "maximum_tracked_features": max((int(r["n_feats"]) for r in visual),default=0),
        "maximum_published_landmarks": max((r["n"] for r in rows if r["kind"] == "landmarks"),default=0),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="+", type=Path)
    arguments = parser.parse_args()
    print(json.dumps({run.name:summarize(run) for run in arguments.runs},indent=2))
