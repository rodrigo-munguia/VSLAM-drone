#!/usr/bin/env python3
"""Aggregate I4-CLOSE F0/B3 oval results into tables."""
from __future__ import annotations

import csv
import json
import math
import statistics
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
ART = ROOT / "artifacts/experiments/lslam-perf-i4-close"
TAB = ROOT / "docs/evidence/lslam-perf-i4-close/tables"
TAB.mkdir(parents=True, exist_ok=True)

EXPS = [
    ("QUAD-F0", "QUAD-F0"),
    ("QUAD-B3", "QUAD-B3"),
    ("FW-F0", "FW-F0"),
    ("FW-B3", "FW-B3"),
]


def med(v):
    return statistics.median(v) if v else float("nan")


def p95(v):
    if not v:
        return float("nan")
    s = sorted(v)
    return s[int(0.95 * (len(s) - 1))]


def load_visual(p: Path):
    rows = list(csv.DictReader(p.open()))
    steady = [
        r
        for r in rows
        if float(r.get("n_feats") or 0) >= 50 and float(r.get("accepted") or 0) > 0
    ]
    return rows, steady


def short_xy(events: Path):
    truth, odom = [], []
    for line in events.open():
        o = json.loads(line)
        if o.get("xyz") is None:
            continue
        if o["kind"] == "truth":
            truth.append((o["k"], o["xyz"]))
        elif o["kind"] == "odom":
            odom.append((o["k"], o["xyz"]))
    truth.sort()
    odom.sort()
    if not truth or not odom:
        return None
    pairs = []
    j = 0
    for k, xyz in odom:
        while j + 1 < len(truth) and abs(truth[j + 1][0] - k) <= abs(truth[j][0] - k):
            j += 1
        best = truth[j]
        if j > 0 and abs(truth[j - 1][0] - k) < abs(best[0] - k):
            best = truth[j - 1]
        if abs(best[0] - k) > 50e6:
            continue
        pairs.append((k, xyz, best[1]))
    if len(pairs) < 20:
        return None
    pairs.sort()
    # Established mapping: drop first 20%
    start = int(0.20 * len(pairs))
    use = pairs[start:]
    # traveled horizontal distance along truth
    dist = 0.0
    for i in range(1, len(use)):
        a, b = use[i - 1][2], use[i][2]
        dist += math.hypot(b[0] - a[0], b[1] - a[1])
    e2 = sum((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 for _, a, b in use)
    xy = math.sqrt(e2 / len(use))
    end_a, end_b = use[-1][1], use[-1][2]
    endpoint = math.hypot(end_a[0] - end_b[0], end_a[1] - end_b[1])
    drift = endpoint / dist if dist > 1e-3 else float("nan")
    span = (use[-1][0] - use[0][0]) / 1e9
    return {
        "rmse_xy": xy,
        "endpoint_h": endpoint,
        "drift_per_m": drift,
        "traveled_m": dist,
        "n": len(use),
        "span_s": span,
    }


def summarize(tag: str, out: Path):
    vis = out / "visual.csv"
    ev = out / "events.jsonl"
    if not vis.exists():
        return None
    rows, steady = load_visual(vis)

    def col(k):
        return [float(r[k]) for r in steady if r.get(k) not in (None, "")]

    comb = [float(r["init_ms"]) + float(r["match_ms"]) for r in steady]
    feats = col("n_feats")
    deltas = [feats[i] - feats[i - 1] for i in range(1, len(feats))]
    # consecutive zero-excl when map may need replenishment (n_feats < 80)
    low_map_zero = 0
    consec = 0
    max_consec = 0
    for r in steady:
        excl = float(r.get("n_init_excl") or -1)
        nf = float(r.get("n_feats") or 0)
        extracting = float(r.get("detect_init_ms") or 0) > 0.5 or float(
            r.get("n_orb_extract") or 0
        ) > 0
        if extracting and excl == 0 and nf < 80:
            low_map_zero += 1
            consec += 1
            max_consec = max(max_consec, consec)
        else:
            consec = 0
    interrupts = sum(
        1
        for r in rows
        if float(r.get("n_feats") or 0) >= 50 and float(r.get("accepted") or 0) == 0
    )
    matches = col("n_matches")
    xy = short_xy(ev) if ev.exists() else None
    span = (
        (float(steady[-1]["mono_ms"]) - float(steady[0]["mono_ms"])) / 1000.0
        if steady
        else 0.0
    )
    return {
        "tag": tag,
        "n_steady": len(steady),
        "span_s": span,
        "total_med": med(col("total_ms")),
        "total_p95": p95(col("total_ms")),
        "comb_med": med(comb),
        "comb_p95": p95(comb),
        "orb_med": med(col("n_orb_extract")),
        "match_cands_med": med(col("n_match_cands")),
        "init_excl_med": med(col("n_init_excl")),
        "n_feats_med": med(feats),
        "n_matches_med": med(matches),
        "n_matches_p10": sorted(matches)[max(0, int(0.10 * (len(matches) - 1)))]
        if matches
        else float("nan"),
        "ransac_med": med(col("ransac_hyps")),
        "shared": sum(int(float(r.get("shared_orb_extract") or 0)) for r in steady),
        "mean_feat_delta": sum(deltas) / len(deltas) if deltas else 0.0,
        "low_map_zero_excl": low_map_zero,
        "max_consec_low_map_zero": max_consec,
        "interrupts": interrupts,
        "xy": xy,
    }


def main():
    results = {}
    for tag, folder in EXPS:
        p = ART / folder
        r = summarize(tag, p)
        results[tag] = r
        print(tag, r)

    with (TAB / "experiment_manifest.csv").open("w") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "experiment",
                "aircraft",
                "frontend",
                "duration_policy",
                "path",
            ]
        )
        for tag, folder in EXPS:
            ac = "quad" if tag.startswith("QUAD") else "fixed_wing"
            fe = "F0" if tag.endswith("F0") else "B3"
            w.writerow(
                [
                    tag,
                    ac,
                    fe,
                    "full_earth_rectangle_oval",
                    str(ART / folder),
                ]
            )

    with (TAB / "operational_performance.csv").open("w") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "experiment",
                "n_steady",
                "span_s",
                "comb_med",
                "comb_p95",
                "total_med",
                "total_p95",
                "orb_extract_med",
                "match_cands_med",
            ]
        )
        for tag, _ in EXPS:
            r = results[tag]
            if not r:
                continue
            w.writerow(
                [
                    tag,
                    r["n_steady"],
                    f"{r['span_s']:.2f}",
                    f"{r['comb_med']:.4f}",
                    f"{r['comb_p95']:.4f}",
                    f"{r['total_med']:.4f}",
                    f"{r['total_p95']:.4f}",
                    f"{r['orb_med']:.1f}",
                    f"{r['match_cands_med']:.1f}",
                ]
            )

    with (TAB / "initialization_replenishment.csv").open("w") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "experiment",
                "n_feats_med",
                "n_init_excl_med",
                "mean_feat_delta",
                "low_map_zero_excl_frames",
                "max_consec_low_map_zero",
            ]
        )
        for tag, _ in EXPS:
            r = results[tag]
            if not r:
                continue
            w.writerow(
                [
                    tag,
                    f"{r['n_feats_med']:.1f}",
                    f"{r['init_excl_med']:.1f}",
                    f"{r['mean_feat_delta']:.4f}",
                    r["low_map_zero_excl"],
                    r["max_consec_low_map_zero"],
                ]
            )

    with (TAB / "tracking_robustness.csv").open("w") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "experiment",
                "n_matches_med",
                "n_matches_p10",
                "ransac_med",
                "interrupts",
            ]
        )
        for tag, _ in EXPS:
            r = results[tag]
            if not r:
                continue
            w.writerow(
                [
                    tag,
                    f"{r['n_matches_med']:.1f}",
                    f"{r['n_matches_p10']:.1f}",
                    f"{r['ransac_med']:.1f}",
                    r["interrupts"],
                ]
            )

    with (TAB / "estimation_comparison.csv").open("w") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "experiment",
                "rmse_xy_m",
                "endpoint_horizontal_m",
                "horizontal_drift_per_m",
                "traveled_m",
                "eval_span_s",
                "n_samples",
                "note",
            ]
        )
        for tag, _ in EXPS:
            r = results[tag]
            if not r or not r["xy"]:
                w.writerow([tag, "NA", "NA", "NA", "NA", "NA", "NA", "unavailable"])
                continue
            x = r["xy"]
            w.writerow(
                [
                    tag,
                    f"{x['rmse_xy']:.4f}",
                    f"{x['endpoint_h']:.4f}",
                    f"{x['drift_per_m']:.6f}",
                    f"{x['traveled_m']:.2f}",
                    f"{x['span_s']:.2f}",
                    x["n"],
                    "odom vs truth nearest; Z omitted (frame caveat)",
                ]
            )


if __name__ == "__main__":
    main()
