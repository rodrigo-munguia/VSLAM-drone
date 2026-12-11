"""Build ros2 launch argv for standalone LocalSLAM."""
from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, List, Optional

from vslam_replay.config_loader import ReplayConfig
from vslam_replay.estimator_params import load_localslam_params


def resolve_launch_calibration_source(
    cfg: ReplayConfig, effective_params_path: Path
) -> str:
    """Prefer yaml when manifest extrinsics are baked into effective YAML."""
    params = load_localslam_params(effective_params_path)
    if cfg.calibration_manifest is not None:
        return "yaml"
    return cfg.calibration_source(params)


def build_localslam_launch_argv(
    cfg: ReplayConfig,
    effective_params_path: Path,
    *,
    use_sim_time: bool,
    launch_globalslam: bool = False,
) -> List[str]:
    if launch_globalslam:
        raise ValueError("GlobalSLAM launch is not supported in REPLAY-B2")
    params = load_localslam_params(effective_params_path)
    cal = resolve_launch_calibration_source(cfg, effective_params_path)
    alt = cfg.altitude_input_mode_resolved(params)
    argv = [
        "ros2",
        "launch",
        "localslam",
        "localslam.launch.py",
        f"params_file:={effective_params_path}",
        f"use_sim_time:={'true' if use_sim_time else 'false'}",
        f"calibration_source:={cal}",
        f"camera_info_image_path:={cfg.camera_info_image_path}",
        f"altitude_input_mode:={alt}",
    ]
    for role, stream in cfg.streams.items():
        remap_key = _remap_launch_arg(role)
        if remap_key and stream.remaps_to:
            # Wire production subscriptions to recorded bag topic names (no bag-side remap).
            argv.append(f"{remap_key}:={stream.bag_topic}")
    return argv


def _remap_launch_arg(role: str) -> Optional[str]:
    return {
        "monocular_camera": "image_topic",
        "camera_calibration": "camera_info_topic",
        "imu_attitude": "imu_topic",
        "downward_range": "downward_range_topic",
        "altitude_relative": "altitude_topic",
        "body_velocity": "body_velocity_topic",
        "external_navigation_xy": "external_position_xy_topic",
    }.get(role)


def launch_env(domain_id: int, repo_install_setup: Path) -> Dict[str, str]:
    import os

    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = str(domain_id)
    env["RCUTILS_LOGGING_BUFFERED_STREAM"] = "1"
    env["_VSLAM_REPO_INSTALL"] = str(repo_install_setup)
    return env


def shell_prefix(repo_root: Path) -> str:
    jazzy = "/opt/ros/jazzy/setup.bash"
    install = repo_root / "install/setup.bash"
    return (
        f"set -eo pipefail; "
        f"source {jazzy}; "
        f"if [[ -f {install} ]]; then source {install}; fi; "
    )