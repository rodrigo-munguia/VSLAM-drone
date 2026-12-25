#!/usr/bin/env python3
"""Aggregate PERF-I2 operational + kernel evidence into tables/plots."""
from __future__ import annotations

import csv
import json
import math
import statistics
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
EV = ROOT / "docs/evidence/lslam-perf-i2"
EXP = ROOT / "artifacts/experiments/lslam-perf-i2"
RUNS = ["QUAD-B0", "QUAD-B1", "FW-B0", "FW-B1"]


def pct(xs, p):
    if not xs:
        return float("nan")
    a = np.asarray(xs, dtype=float)
    return float(np.percentile(a, p))


def med(xs):
    return float(np.median(xs)) if xs else float("nan")


def load_visual(path: Path):
    with path.open() as f:
        return list(csv.DictReader(f))


def steady_corr(rows):
    out = []
    for r in rows:
        try:
            if int(float(r.get("n_feats", 0) or 0)) < 50:
                continue
            if int(float(r.get("accepted", 0) or 0)) <= 0:
                continue
            out.append(r)
        except Exception:
            continue
    return out


def fget(r, k, default=0.0):
    try:
        return float(r.get(k, default) or default)
    except Exception:
        return default


def summarize_visual(rows):
    s = steady_corr(rows)
    keys = [
        "correct_ms",
        "total_ms",
        "li_batch_ms",
        "rescue_ms",
        "hi_batch_ms",
        "ransac_hyp_ms",
        "ransac_hyp_matrix_ms",
        "match_ms",
        "init_ms",
        "detect_match_ms",
        "detect_init_ms",
        "delete_ms",
        "n_feats",
        "n_matches",
        "n_li",
        "n_hi",
        "ransac_hyps",
        "x_len",
    ]
    out = {"n_rows": len(rows), "n_steady": len(s)}
    for k in keys:
        vals = [fget(r, k) for r in s]
        out[f"{k}_med"] = med(vals)
        out[f"{k}_p95"] = pct(vals, 95)
        out[f"{k}_p99"] = pct(vals, 99)
    return out


def summarize_stage(path: Path):
    if not path.is_file():
        return {}
    by = {}
    with path.open() as f:
        for r in csv.DictReader(f):
            st = r.get("stage", "")
            by.setdefault(st, []).append(float(r.get("ms", 0) or 0))
    out = {}
    for st, vals in by.items():
        out[st] = {
            "count": len(vals),
            "med_ms": med(vals),
            "p95_ms": pct(vals, 95),
            "sum_ms": float(sum(vals)),
            "mean_ms": float(np.mean(vals)),
        }
    return out


def load_events_rmse(run_dir: Path):
    # Lightweight copy of assess_a8 core
    truth, aligned, odom = [], [], []
    with (run_dir / "events.jsonl").open() as f:
        for line in f:
            row = json.loads(line)
            kind = row.get("kind")
            if kind == "truth":
                truth.append((row["k"], row["xyz"]))
            elif kind == "aligned":
                aligned.append((row["k"], row["xyz"]))
            elif kind in ("odometry", "odom"):
                xyz = row.get("xyz") or row.get("p")
                if xyz is not None:
                    odom.append((row["k"], xyz))
    gt = aligned if len(aligned) > 10 else truth
    if not gt or not odom:
        return {"mission_complete": False}
    ks = np.asarray([g[0] for g in gt], float)
    gxyz = np.asarray([g[1] for g in gt], float)
    oks = np.asarray([o[0] for o in odom], float)
    oxyz = np.asarray([o[1] for o in odom], float)
    m = (oks >= ks[0]) & (oks <= ks[-1])
    oks, oxyz = oks[m], oxyz[m]
    idx = np.clip(np.searchsorted(ks, oks, side="left"), 1, len(ks) - 1)
    t0, t1 = ks[idx - 1], ks[idx]
    w = np.where(t1 > t0, (oks - t0) / (t1 - t0), 0.0)
    gt_i = (1.0 - w)[:, None] * gxyz[idx - 1] + w[:, None] * gxyz[idx]
    err = oxyz - gt_i
    e_xy = np.linalg.norm(err[:, :2], axis=1)
    e_3d = np.linalg.norm(err, axis=1)
    return {
        "mission_complete": True,
        "n_matched": int(err.shape[0]),
        "rmse_xy_m": float(np.sqrt(np.mean(e_xy**2))),
        "rmse_z_m": float(np.sqrt(np.mean(err[:, 2] ** 2))),
        "rmse_3d_m": float(np.sqrt(np.mean(e_3d**2))),
        "endpoint_3d_m": float(e_3d[-1]),
    }


def parse_maps(path: Path):
    if not path.is_file():
        return "unknown"
    t = path.read_text(errors="ignore")
    if "openblas" in t.lower() or "libopenblas" in t:
        return "openblas"
    if "/blas/libblas" in t:
        return "netlib"
    return "unknown"


def parse_time_txt(path: Path):
    out = {}
    if not path.is_file():
        return out
    for line in path.read_text(errors="ignore").splitlines():
        if ":" not in line:
            continue
        k, v = line.split(":", 1)
        k, v = k.strip(), v.strip()
        if "Maximum resident set size" in k:
            out["peak_rss_kb"] = int(v)
        if "User time" in k:
            out["user_s"] = float(v)
        if "System time" in k:
            out["sys_s"] = float(v)
        if "Elapsed (wall clock)" in k:
            out["wall"] = v
        if "Percent of CPU" in k:
            out["cpu_pct"] = v
    return out


def write_csv(path: Path, rows: list[dict]):
    path.parent.mkdir(parents=True, exist_ok=True)
    if not rows:
        path.write_text("")
        return
    keys = list(rows[0].keys())
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)


def maybe_plot():
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except Exception as e:
        print("matplotlib unavailable:", e)
        return

    plots = EV / "plots"
    plots.mkdir(parents=True, exist_ok=True)

    # Kernel: netlib vs openblas1 for structured_batch and P_minus_KA at N=100
    ker = list(csv.DictReader((EV / "tables/kernel_scaling.csv").open()))
    for ker_name, title in [
        ("structured_batch_B", "Structured batch correction"),
        ("P_minus_KA", "Dense posterior P - K*A"),
    ]:
        fig, ax = plt.subplots(figsize=(7, 4))
        for backend, style in [("netlib", "-o"), ("openblas1", "-s")]:
            xs, ys = [], []
            for M in [10, 20, 40, 47, 52, 60, 80]:
                for r in ker:
                    if (
                        r["backend"] == backend
                        and r["kernel"] == ker_name
                        and int(r["N"]) == 100
                        and int(r["M"]) == M
                    ):
                        xs.append(M)
                        ys.append(float(r["med_ms"]))
            ax.plot(xs, ys, style, label=backend)
        ax.set_xlabel("M observations")
        ax.set_ylabel("median ms")
        ax.set_title(f"{title} (N=100 landmarks)")
        ax.legend()
        ax.grid(True, alpha=0.3)
        fig.tight_layout()
        fig.savefig(plots / f"kernel_{ker_name}_N100.png", dpi=120)
        plt.close(fig)

    # Scaling vs N at M=47
    fig, ax = plt.subplots(figsize=(7, 4))
    for backend, style in [("netlib", "-o"), ("openblas1", "-s")]:
        xs, ys = [], []
        for N in [25, 50, 100, 150, 200, 250]:
            for r in ker:
                if (
                    r["backend"] == backend
                    and r["kernel"] == "P_minus_KA"
                    and int(r["N"]) == N
                    and int(r["M"]) == 47
                ):
                    xs.append(N)
                    ys.append(float(r["med_ms"]))
        ax.plot(xs, ys, style, label=backend)
    ax.set_xlabel("N landmarks")
    ax.set_ylabel("median ms")
    ax.set_title("P - K*A scaling (M=47)")
    ax.legend()
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(plots / "kernel_Pka_scaling_N.png", dpi=120)
    plt.close(fig)

    # Optional thread scalability at N=100 M=47
    fig, ax = plt.subplots(figsize=(6, 4))
    for ker_name in ["P_minus_KA", "structured_batch_B", "inv_S"]:
        xs, ys = [], []
        for backend, T in [("openblas1", 1), ("openblas2", 2), ("openblas4", 4)]:
            for r in ker:
                if (
                    r["backend"] == backend
                    and r["kernel"] == ker_name
                    and int(r["N"]) == 100
                    and int(r["M"]) == 47
                ):
                    xs.append(T)
                    ys.append(float(r["med_ms"]))
        ax.plot(xs, ys, "-o", label=ker_name)
    ax.set_xlabel("OPENBLAS_NUM_THREADS")
    ax.set_ylabel("median ms")
    ax.set_title("Thread scalability (N=100 M=47)")
    ax.legend()
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(plots / "thread_scalability.png", dpi=120)
    plt.close(fig)

    # Operational latency bars if summary exists
    op = EV / "tables/operational_stage_comparison.csv"
    if op.is_file():
        rows = list(csv.DictReader(op.open()))
        labels = [r["run"] for r in rows]
        fig, ax = plt.subplots(figsize=(8, 4))
        x = np.arange(len(labels))
        w = 0.35
        ax.bar(x - w / 2, [float(r["correct_med"]) for r in rows], w, label="correct_ms")
        ax.bar(x + w / 2, [float(r["total_med"]) for r in rows], w, label="total_ms")
        ax.set_xticks(x)
        ax.set_xticklabels(labels, rotation=15)
        ax.set_ylabel("median ms")
        ax.set_title("Operational visual latency")
        ax.legend()
        ax.grid(True, axis="y", alpha=0.3)
        fig.tight_layout()
        fig.savefig(plots / "operational_visual_latency.png", dpi=120)
        plt.close(fig)

    nv = EV / "tables/nonvisual_timing_summary.csv"
    if nv.is_file():
        rows = list(csv.DictReader(nv.open()))
        # Pivot: run x stage sum_ms
        stages = sorted({r["stage"] for r in rows})
        runs = sorted({r["run"] for r in rows})
        fig, ax = plt.subplots(figsize=(9, 4))
        x = np.arange(len(runs))
        bottom = np.zeros(len(runs))
        for st in stages:
            vals = []
            for run in runs:
                hit = [float(r["sum_ms"]) for r in rows if r["run"] == run and r["stage"] == st]
                vals.append(hit[0] if hit else 0.0)
            ax.bar(x, vals, bottom=bottom, label=st)
            bottom += np.asarray(vals)
        ax.set_xticks(x)
        ax.set_xticklabels(runs, rotation=15)
        ax.set_ylabel("cumulative ms")
        ax.set_title("Nonvisual cumulative demand")
        ax.legend(fontsize=8, ncol=2)
        fig.tight_layout()
        fig.savefig(plots / "nonvisual_demand.png", dpi=120)
        plt.close(fig)

    # Bottleneck pie for QUAD-B1 if present
    op = EV / "tables/operational_stage_comparison.csv"
    if op.is_file():
        rows = {r["run"]: r for r in csv.DictReader(op.open())}
        if "QUAD-B1" in rows:
            r = rows["QUAD-B1"]
            parts = [
                ("ORB/match", float(r.get("match_med", 0) or 0)),
                ("init ORB", float(r.get("init_med", 0) or 0)),
                ("LI batch", float(r.get("li_med", 0) or 0)),
                ("hyp", float(r.get("hyp_ms_med", 0) or 0)),
                ("other correct", max(
                    0.0,
                    float(r.get("correct_med", 0) or 0)
                    - float(r.get("li_med", 0) or 0)
                    - float(r.get("hyp_ms_med", 0) or 0),
                )),
            ]
            fig, ax = plt.subplots(figsize=(5, 5))
            ax.pie([p[1] for p in parts], labels=[p[0] for p in parts], autopct="%1.0f%%")
            ax.set_title("QUAD-B1 visual stage share (medians)")
            fig.tight_layout()
            fig.savefig(plots / "bottleneck_quad_b1.png", dpi=120)
            plt.close(fig)


def main():
    EV.mkdir(parents=True, exist_ok=True)
    (EV / "tables").mkdir(exist_ok=True)
    (EV / "plots").mkdir(exist_ok=True)

    op_rows = []
    nv_rows = []
    cpu_rows = []
    est_rows = []
    runtime_rows = []
    thread_rows = []

    for run in RUNS:
        d = EXP / run
        if not d.is_dir():
            print("missing", d)
            continue
        vis = load_visual(d / "visual.csv") if (d / "visual.csv").is_file() else []
        vs = summarize_visual(vis)
        row = {
            "run": run,
            "n_rows": vs.get("n_rows", 0),
            "n_steady": vs.get("n_steady", 0),
            "N_med": vs.get("n_feats_med"),
            "n_matches_med": vs.get("n_matches_med"),
            "hyps_med": vs.get("ransac_hyps_med"),
            "hyps_p95": vs.get("ransac_hyps_p95"),
            "n_li_med": vs.get("n_li_med"),
            "n_hi_med": vs.get("n_hi_med"),
            "hyp_ms_med": vs.get("ransac_hyp_ms_med"),
            "hyp_mat_med": vs.get("ransac_hyp_matrix_ms_med"),
            "li_med": vs.get("li_batch_ms_med"),
            "li_p95": vs.get("li_batch_ms_p95"),
            "rescue_med": vs.get("rescue_ms_med"),
            "hi_med": vs.get("hi_batch_ms_med"),
            "correct_med": vs.get("correct_ms_med"),
            "correct_p95": vs.get("correct_ms_p95"),
            "total_med": vs.get("total_ms_med"),
            "total_p95": vs.get("total_ms_p95"),
            "match_med": vs.get("match_ms_med"),
            "init_med": vs.get("init_ms_med"),
            "detect_match_med": vs.get("detect_match_ms_med"),
            "detect_init_med": vs.get("detect_init_ms_med"),
            "delete_med": vs.get("delete_ms_med"),
            "x_len_med": vs.get("x_len_med"),
        }
        op_rows.append(row)

        stages = summarize_stage(d / "stage_profile.csv")
        for st, s in stages.items():
            nv_rows.append(
                {
                    "run": run,
                    "stage": st,
                    "count": s["count"],
                    "med_ms": s["med_ms"],
                    "p95_ms": s["p95_ms"],
                    "sum_ms": s["sum_ms"],
                    "mean_ms": s["mean_ms"],
                }
            )

        maps = parse_maps(d / "proc_maps_blas_mid.txt")
        if maps == "unknown":
            maps = parse_maps(d / "proc_maps_blas.txt")
        meta = {}
        if (d / "run_meta.txt").is_file():
            for line in (d / "run_meta.txt").read_text().splitlines():
                if "=" in line:
                    k, v = line.split("=", 1)
                    meta[k] = v
        runtime_rows.append(
            {
                "run": run,
                "backend_declared": meta.get("backend", ""),
                "verified_maps": maps,
                "OPENBLAS_NUM_THREADS": meta.get("OPENBLAS_NUM_THREADS", ""),
                "lib_sha": meta.get("lib_sha", "")[:16],
                "blas_alt": meta.get("blas_alt", ""),
            }
        )
        thread_rows.append(
            {
                "run": run,
                "OPENBLAS_NUM_THREADS": meta.get("OPENBLAS_NUM_THREADS", "unset"),
                "OPENCV_NUM_THREADS": "1",
                "expected_blas_workers": 1 if meta.get("backend") == "b1" else 1,
                "notes": "OpenBLAS pthread; ROS/DDS threads unrelated",
            }
        )

        tinfo = parse_time_txt(d / "time.txt")
        cpu_rows.append(
            {
                "run": run,
                "peak_rss_kb": tinfo.get("peak_rss_kb", ""),
                "user_s": tinfo.get("user_s", ""),
                "sys_s": tinfo.get("sys_s", ""),
                "wall": tinfo.get("wall", ""),
                "cpu_pct": tinfo.get("cpu_pct", ""),
                "nonvisual_sum_ms": sum(s["sum_ms"] for s in stages.values()),
            }
        )

        est = load_events_rmse(d)
        est["run"] = run
        est_rows.append(est)
        print(run, "correct_med", row.get("correct_med"), "rmse_xy", est.get("rmse_xy_m"))

    write_csv(EV / "tables/operational_stage_comparison.csv", op_rows)
    write_csv(EV / "tables/nonvisual_timing_summary.csv", nv_rows)
    write_csv(EV / "tables/cpu_memory_comparison.csv", cpu_rows)
    write_csv(EV / "tables/operational_estimation_comparison.csv", est_rows)
    write_csv(EV / "tables/runtime_backend_verification.csv", runtime_rows)
    write_csv(EV / "tables/thread_verification.csv", thread_rows)

    # Backend configuration table
    write_csv(
        EV / "tables/backend_configuration.csv",
        [
            {
                "variant": "B0",
                "backend": "netlib reference",
                "threads": 1,
                "selection": "system alternatives (default)",
                "package": "libblas3 / liblapack3 3.12.0",
            },
            {
                "variant": "B1",
                "backend": "OpenBLAS 0.3.26 pthread",
                "threads": 1,
                "selection": "LD_LIBRARY_PATH isolated prefix + OPENBLAS_NUM_THREADS=1",
                "package": "libopenblas0-pthread extracted deb",
            },
            {
                "variant": "B2",
                "backend": "OpenBLAS 0.3.26 pthread",
                "threads": 2,
                "selection": "informational kernels only",
                "package": "same",
            },
            {
                "variant": "B3",
                "backend": "OpenBLAS 0.3.26 pthread",
                "threads": 4,
                "selection": "informational kernels only",
                "package": "same",
            },
        ],
    )

    # Updated optimization opportunities (filled after ops)
    if op_rows:
        b1 = next((r for r in op_rows if r["run"] == "QUAD-B1"), op_rows[-1])
        write_csv(
            EV / "tables/optimization_opportunities_updated.csv",
            [
                {
                    "rank": 1,
                    "item": "ORB detect/describe + match",
                    "approx_med_ms": b1.get("match_med"),
                    "class": "C-policy",
                    "note": "Still dominant after OpenBLAS",
                },
                {
                    "rank": 2,
                    "item": "Feature init ORB",
                    "approx_med_ms": b1.get("init_med"),
                    "class": "C-policy",
                    "note": "Policy-bound",
                },
                {
                    "rank": 3,
                    "item": "Residual LI batch / P-KA",
                    "approx_med_ms": b1.get("li_med"),
                    "class": "A-structure",
                    "note": "Much smaller with OpenBLAS; further structure optional",
                },
                {
                    "rank": 4,
                    "item": "Prediction / aux corrections",
                    "approx_med_ms": "see nonvisual",
                    "class": "A-structure",
                    "note": "Rollback backups / selectors",
                },
                {
                    "rank": 5,
                    "item": "Quat cov normalize / full P copy",
                    "approx_med_ms": "small",
                    "class": "A-memory",
                    "note": "Not BLAS-bound",
                },
            ],
        )

    maybe_plot()
    print("analyze_i2 complete")


if __name__ == "__main__":
    main()
