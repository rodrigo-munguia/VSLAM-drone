#!/usr/bin/env python3
"""Print human summary of lslam_time_diag/v1 JSON."""
from __future__ import annotations

import argparse
import json
import sys


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("summary_json", nargs="?", default="/tmp/lslam_time_diag_summary.json")
    args = p.parse_args()
    with open(args.summary_json, encoding="utf-8") as f:
        d = json.load(f)
    pred = d.get("prediction", {})
    print(f"schema: {d.get('schema')}")
    print("prediction:")
    for k in (
        "pred_executed",
        "gate_throttled",
        "cap_activations",
        "cum_requested_wall_s",
        "cum_applied_pred_s",
        "cum_cap_truncated_s",
    ):
        print(f"  {k}: {pred.get(k)}")
    lim = d.get("limitations", {})
    if lim:
        print("limitations:")
        for k, v in lim.items():
            print(f"  {k}: {v}")
    return 0


if __name__ == "__main__":
    sys.exit(main())