"""Plot2 sidecar argv and topic wiring for standalone replay."""
from __future__ import annotations

from pathlib import Path
from typing import List, Optional

from vslam_replay.config_loader import ReplayConfig
from vslam_replay.paths import repo_root


PLOT_ODOM = "/EKFslam/odometry"
PLOT_PATH = "/EKFslam/path"
PLOT_LANDMARKS = "/EKFslam/landmarks"
PLOT_LSLAM_DATA = "/lslam_data_topic"
PLOT_FRAME = "/vslam_replay/plot_frame"
PLOT_GT = "/vslam_replay/plot_gt"


def resolve_viewer(cli_viewer: Optional[str], raw: dict) -> str:
    viewer = (cli_viewer or "").strip().lower()
    if not viewer:
        est = raw.get("estimator", {}) or {}
        launch = est.get("launch", {}) or {}
        viewer = str(launch.get("viewer", "none")).strip().lower()
    if viewer in ("", "none", "false", "off"):
        return "none"
    if viewer == "plot2":
        return "plot2"
    if viewer in ("rviz", "rviz2"):
        raise ValueError("RViz is not supported in REPLAY-B3a; use --viewer plot2 or none")
    raise ValueError(f"unsupported --viewer {viewer!r} (use none or plot2)")


def plot2_launch_file() -> Path:
    return repo_root() / "tools/rosbag_replay/launch/replay_plot2.launch.py"


def plot2_params_file(cfg: ReplayConfig) -> Path:
    return cfg.localslam_params


def build_plot2_launch_argv(cfg: ReplayConfig, *, use_sim_time: bool = True) -> List[str]:
    launch_py = plot2_launch_file()
    params = plot2_params_file(cfg)
    return [
        "ros2",
        "launch",
        str(launch_py),
        f"params_file:={params}",
        f"use_sim_time:={'true' if use_sim_time else 'false'}",
        f"odometry_topic:={PLOT_ODOM}",
        f"path_topic:={PLOT_PATH}",
        f"landmarks_topic:={PLOT_LANDMARKS}",
        f"frame_topic:={PLOT_FRAME}",
        f"gt_topic:={PLOT_GT}",
        f"lslam_data_topic:={PLOT_LSLAM_DATA}",
    ]


def _estimation_start_acq_s(cfg: ReplayConfig) -> Optional[float]:
    """Acquisition-time SLAM start for Plot2 GT buffering (optional)."""
    raw = cfg.raw.get("lifecycle") or {}
    events_rel = raw.get("events_csv") or raw.get("flight_events_csv")
    if not events_rel:
        return None
    try:
        from vslam_replay.lifecycle_events import (
            resolve_events_path,
            parse_flight_events_csv,
        )

        marks = parse_flight_events_csv(
            resolve_events_path(str(events_rel), cfg.config_path)
        )
        return float(marks.start_slam_acq_s)
    except Exception:
        return None


def build_plot_bridge_argv(cfg: ReplayConfig, *, gt_topic: str | None = None) -> List[str]:
    import sys

    image = cfg.streams["monocular_camera"].bag_topic
    argv = [
        sys.executable,
        "-m",
        "vslam_replay.plot_bridge",
        "--image-topic",
        image,
    ]
    gt = cfg.streams.get("ground_truth_odom")
    gt_topic = gt_topic or (gt.bag_topic if gt else None)
    if gt_topic:
        argv.extend(["--gt-odom-topic", gt_topic])
    argv.extend(["--dest-frame", "odom"])
    t_start = _estimation_start_acq_s(cfg)
    if t_start is not None:
        argv.extend(["--estimation-start-s", str(t_start)])
    return argv


def plot2_topic_map() -> dict:
    return {
        "odometry": PLOT_ODOM,
        "path": PLOT_PATH,
        "landmarks": PLOT_LANDMARKS,
        "lslam_data_topic": PLOT_LSLAM_DATA,
        "Frame_topic": PLOT_FRAME,
        "GT_topic": PLOT_GT,
        "Subscribe_global_outputs": False,
        "axis_transform": "none_copy_published_coordinates",
    }
