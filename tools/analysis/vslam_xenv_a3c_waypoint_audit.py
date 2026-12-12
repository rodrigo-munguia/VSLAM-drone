#!/usr/bin/env python3
"""Waypoint-adjacent GT speed audit: Isaac B1 bag vs Webots gt.csv (VSLAM-XENV-A3c)."""
from __future__ import annotations

import argparse
import csv
import json
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions

# ENU takeoff-relative [east, north, up]
WAYPOINTS_ISAAC_ENU = [
    ("start_corner", -255.0, -125.0),
    ("mid_N_side", -255.0, -75.0),
    ("corner_2", -255.0, -25.0),
    ("mid_E_top", -180.0, -25.0),
    ("corner_3", -105.0, -25.0),
    ("mid_S_side", -105.0, -75.0),
    ("corner_4", -105.0, -125.0),
    ("mid_W_bottom", -180.0, -125.0),
    ("closing", -255.0, -125.0),
]
# Webots /GT_topic public frame after StartSLAM: rectangle legs 150 m (x) × 100 m (y).
WAYPOINTS_WEBOTS_LOCAL = [
    ("start_corner", 0.0, 0.0),
    ("mid_N_side", 0.0, 50.0),
    ("corner_2", 0.0, 100.0),
    ("mid_E_top", 75.0, 100.0),
    ("corner_3", 150.0, 100.0),
    ("mid_S_side", 150.0, 50.0),
    ("corner_4", 150.0, 0.0),
    ("mid_W_bottom", 75.0, 0.0),
    ("closing", 0.0, 0.0),
]
MIDS = {"mid_N_side", "mid_E_top", "mid_S_side", "mid_W_bottom"}
CORNERS = {"start_corner", "corner_2", "corner_3", "corner_4", "closing"}


@dataclass
class Track:
    label: str
    t: np.ndarray  # seconds
    east: np.ndarray
    north: np.ndarray
    time_note: str


def load_isaac_bag(bag_uri: Path) -> Track:
    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_uri), storage_id="mcap"),
        ConverterOptions("cdr", "cdr"),
    )
    Odom = get_message("nav_msgs/msg/Odometry")
    ts, e, n = [], [], []
    while reader.has_next():
        topic, data, _rec = reader.read_next()
        if topic != "/slam/truth/odom":
            continue
        msg = deserialize_message(data, Odom)
        ts.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        e.append(msg.pose.pose.position.x)
        n.append(msg.pose.pose.position.y)
    t = np.array(ts, dtype=np.float64)
    order = np.argsort(t)
    return Track(
        "isaac_b1",
        t[order],
        np.array(e, dtype=np.float64)[order],
        np.array(n, dtype=np.float64)[order],
        "header.stamp on /slam/truth/odom (acquisition / PX4 boot domain per dataset.yaml)",
    )


def load_webots_gt(csv_path: Path) -> Track:
    rows = []
    for r in csv.DictReader(csv_path.open()):
        rows.append((float(r["t"]), float(r["x"]), float(r["y"])))
    if not rows:
        raise SystemExit(f"empty gt: {csv_path}")
    arr = np.array(rows, dtype=np.float64)
    order = np.argsort(arr[:, 0])
    arr = arr[order]
    # gt.csv x,y = public GT ENU east/north (same frame as Isaac truth_enu legs).
    return Track(
        "webots_a3b",
        arr[:, 0],
        arr[:, 1],
        arr[:, 2],
        "PointStamped header stamp on /GT_topic (sim time)",
    )


def nearest_time(track: Track, east: float, north: float) -> tuple[int, float]:
    d2 = (track.east - east) ** 2 + (track.north - north) ** 2
    i = int(np.argmin(d2))
    return i, float(np.sqrt(d2[i]))


def speed_series(t: np.ndarray, east: np.ndarray, north: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    xyz = np.column_stack([east, north, np.zeros_like(east)])
    dt = np.diff(t)
    d = np.linalg.norm(np.diff(xyz, axis=0), axis=1)
    spd = d / np.maximum(dt, 1e-9)
    t_mid = 0.5 * (t[:-1] + t[1:])
    return t_mid, spd


def window_min_speed(t_mid: np.ndarray, spd: np.ndarray, center_t: float, half_window_s: float) -> float:
    m = (t_mid >= center_t - half_window_s) & (t_mid <= center_t + half_window_s)
    if not np.any(m):
        return float("nan")
    return float(np.min(spd[m]))


def count_stops(t_mid: np.ndarray, spd: np.ndarray, thresh: float = 0.35, min_dur_s: float = 0.4) -> list[dict]:
    low = spd < thresh
    stops = []
    i = 0
    while i < len(low):
        if not low[i]:
            i += 1
            continue
        j = i
        while j < len(low) and low[j]:
            j += 1
        dur = t_mid[j - 1] - t_mid[i] if j > i else 0.0
        if dur >= min_dur_s:
            stops.append(
                {
                    "t_start_s": float(t_mid[i]),
                    "t_end_s": float(t_mid[j - 1]),
                    "duration_s": float(dur),
                    "min_speed_m_s": float(np.min(spd[i:j])),
                }
            )
        i = j
    return stops


def waypoint_report(
    track: Track, waypoints: list[tuple[str, float, float]], half_window_s: float = 4.0
) -> list[dict]:
    t_mid, spd = speed_series(track.t, track.east, track.north)
    rows = []
    for name, east, north in waypoints:
        idx, miss_m = nearest_time(track, east, north)
        ct = track.t[idx]
        vmin = window_min_speed(t_mid, spd, ct, half_window_s)
        vmax = window_min_speed  # placeholder
        w = (t_mid >= ct - half_window_s) & (t_mid <= ct + half_window_s)
        vmax_w = float(np.max(spd[w])) if np.any(w) else float("nan")
        med_w = float(np.median(spd[w])) if np.any(w) else float("nan")
        rows.append(
            {
                "name": name,
                "kind": "mid" if name in MIDS else "corner",
                "east_m": east,
                "north_m": north,
                "nearest_t_s": float(ct),
                "miss_distance_m": miss_m,
                "speed_min_±window": vmin,
                "speed_median_±window": med_w,
                "speed_max_±window": vmax_w,
                "stopped_under_0_35_m_s": bool(vmin < 0.35),
                "window_half_s": half_window_s,
            }
        )
    return rows


def cruise_fraction(t_mid: np.ndarray, spd: np.ndarray, t0: float, t1: float) -> dict:
    m = (t_mid >= t0) & (t_mid <= t1)
    if not np.any(m):
        return {"fraction_4p5_5p5": 0.0, "samples": 0}
    s = spd[m]
    return {
        "fraction_4p5_5p5": float(np.mean((s >= 4.5) & (s <= 5.5))),
        "samples": int(len(s)),
        "median_m_s": float(np.median(s)),
        "p95_m_s": float(np.percentile(s, 95)),
    }


def parse_settled_vh(log_path: Path) -> list[dict]:
    pat = re.compile(r"unified SETTLED id=(\d+).*vh=([-\d.eE+]+)")
    out = []
    for line in log_path.read_text(errors="replace").splitlines():
        m = pat.search(line)
        if m:
            out.append(
                {
                    "request_id": int(m.group(1)),
                    "vh_at_settle_m_s": float(m.group(2)),
                }
            )
    return out


def closing_pass_time(track: Track, east: float, north: float, after_t: float) -> float:
    d2 = (track.east - east) ** 2 + (track.north - north) ** 2
    cand = np.where((track.t > after_t) & (d2 < 4.0))[0]
    if len(cand) == 0:
        return float(track.t[-1])
    return float(track.t[cand[-1]])


def plot_speed(track: Track, out_png: Path, title: str, markers: Iterable[tuple[str, float, str]]) -> None:
    t_mid, spd = speed_series(track.t, track.east, track.north)
    fig, ax = plt.subplots(figsize=(12, 4))
    ax.plot(t_mid, spd, "k-", lw=0.6)
    ax.axhline(5.0, color="C2", ls="--", lw=0.8, label="5 m/s")
    ax.axhline(0.35, color="C3", ls=":", lw=0.8, label="stop thresh 0.35 m/s")
    for name, t_s, kind in markers:
        color = "C1" if kind == "mid" else "C0"
        ax.axvline(t_s, color=color, alpha=0.5, lw=0.9)
        ax.text(t_s, ax.get_ylim()[1] * 0.95, name.replace("_", "\n"), fontsize=6, ha="center", va="top")
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Horizontal speed |dpos/dt| [m/s]")
    ax.set_title(title)
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right", fontsize=8)
    fig.savefig(out_png, dpi=150, bbox_inches="tight")
    plt.close(fig)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--isaac-bag", type=Path, required=True)
    ap.add_argument("--webots-gt", type=Path, required=True)
    ap.add_argument("--webots-log", type=Path, default=None)
    ap.add_argument("-o", "--out-dir", type=Path, required=True)
    args = ap.parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)

    isaac = load_isaac_bag(args.isaac_bag)
    webots = load_webots_gt(args.webots_gt)

    isaac_wp = waypoint_report(isaac, WAYPOINTS_ISAAC_ENU)
    webots_wp = waypoint_report(webots, WAYPOINTS_WEBOTS_LOCAL)

    t_i_mid, spd_i = speed_series(isaac.t, isaac.east, isaac.north)
    t_w_mid, spd_w = speed_series(webots.t, webots.east, webots.north)

    # rectangle traversal window: first corner after start to closing corner nearest t
    i0 = next(r for r in isaac_wp if r["name"] == "corner_2")["nearest_t_s"]
    i1 = closing_pass_time(isaac, -255.0, -125.0, after_t=i0 + 10.0)
    w0 = next(r for r in webots_wp if r["name"] == "corner_2")["nearest_t_s"]
    w1 = closing_pass_time(webots, 0.0, 0.0, after_t=w0 + 10.0)

    report = {
        "isaac": {
            "time_base": isaac.time_note,
            "duration_s": float(isaac.t[-1] - isaac.t[0]),
            "waypoints": isaac_wp,
            "stops_lt_0_35_m_s": count_stops(t_i_mid, spd_i),
            "rectangle_cruise": cruise_fraction(t_i_mid, spd_i, i0, i1),
            "rectangle_span_s": [i0, i1],
        },
        "webots_a3b": {
            "time_base": webots.time_note,
            "duration_s": float(webots.t[-1] - webots.t[0]),
            "waypoints": webots_wp,
            "stops_lt_0_35_m_s": count_stops(t_w_mid, spd_w),
            "rectangle_cruise": cruise_fraction(t_w_mid, spd_w, w0, w1),
            "rectangle_span_s": [w0, w1],
        },
        "reference_plan_note": (
            "Isaac zaca_benchmark_b1_rectangle_70m.yaml inserts hover:2 after every waypoint "
            "(including four collinear midpoints); slam_flight fly_plan() waits within 2 m then hovers."
        ),
        "webots_control_note": (
            "Each pointa issues independent unified trajectory and blocks until SETTLED "
            "(position band + dwell; terminal vh near zero). No timed hover in plan file."
        ),
    }
    if args.webots_log and args.webots_log.is_file():
        report["webots_a3b"]["settle_vh_from_log"] = parse_settled_vh(args.webots_log)

    (args.out_dir / "waypoint_audit.json").write_text(json.dumps(report, indent=2) + "\n")

    def markers(wp_rows):
        return [(r["name"], r["nearest_t_s"], r["kind"]) for r in wp_rows]

    plot_speed(
        isaac,
        args.out_dir / "isaac_gt_speed_waypoints.png",
        "Isaac B1 GT horizontal speed (truth/odom)",
        markers(isaac_wp),
    )
    plot_speed(
        webots,
        args.out_dir / "webots_a3b_gt_speed_waypoints.png",
        "Webots A3b GT horizontal speed",
        markers(webots_wp),
    )

    # overlay comparison (normalize time to rectangle start)
    fig, ax = plt.subplots(figsize=(12, 4))
    mi = (t_i_mid >= i0) & (t_i_mid <= i1)
    mw = (t_w_mid >= w0) & (t_w_mid <= w1)
    ax.plot(t_i_mid[mi] - i0, spd_i[mi], label="Isaac", lw=0.7)
    ax.plot(t_w_mid[mw] - w0, spd_w[mw], label="Webots A3b", lw=0.7, alpha=0.85)
    ax.axhline(5.0, color="C2", ls="--")
    ax.set_xlabel("Time since corner_2 nearest approach [s]")
    ax.set_ylabel("Speed [m/s]")
    ax.set_title("Rectangle leg speed (time-aligned at corner_2)")
    ax.legend()
    ax.grid(True, alpha=0.3)
    fig.savefig(args.out_dir / "rectangle_speed_overlay.png", dpi=150, bbox_inches="tight")
    plt.close(fig)

    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()