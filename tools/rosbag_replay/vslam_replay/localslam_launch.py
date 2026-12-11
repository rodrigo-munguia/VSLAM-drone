"""Build ros2 launch argv for standalone LocalSLAM."""
from __future__ import annotations

import os
from pathlib import Path
from typing import Any, Dict, List, Optional

from vslam_replay.config_loader import ReplayConfig
from vslam_replay.estimator_params import load_localslam_params


def resolve_localslam_install_setup(repo_root: Path) -> Path:
    """Prefer explicit overlay env, else the replay repo install/setup.bash.

    Env (first wins):
      VSLAM_LOCALSLAM_SETUP
      UAV_LOCALSLAM_INSTALL_SETUP
    """
    for key in ("VSLAM_LOCALSLAM_SETUP", "UAV_LOCALSLAM_INSTALL_SETUP"):
        raw = (os.environ.get(key) or "").strip()
        if not raw:
            continue
        path = Path(raw).expanduser().resolve()
        if not path.is_file():
            raise FileNotFoundError(
                f"{key}={raw!r} is not a readable setup.bash"
            )
        return path
    return (repo_root / "install" / "setup.bash").resolve()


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
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = str(domain_id)
    env["RCUTILS_LOGGING_BUFFERED_STREAM"] = "1"
    setup = Path(repo_install_setup).expanduser().resolve()
    env["_VSLAM_REPO_INSTALL"] = str(setup)
    env["VSLAM_LOCALSLAM_SETUP"] = str(setup)
    return env


def shell_prefix(repo_root: Path, *, install_setup: Optional[Path] = None) -> str:
    jazzy = "/opt/ros/jazzy/setup.bash"
    install = Path(install_setup) if install_setup is not None else (
        repo_root / "install/setup.bash"
    )
    return (
        f"set -eo pipefail; "
        f"source {jazzy}; "
        f"if [[ -f {install} ]]; then source {install}; fi; "
    )


def init_protocol_forces_start_paused(
    init_protocol: Optional[Dict[str, Any]],
    *,
    playback_start_acq_s: Optional[float],
) -> bool:
    """A6c reset@preroll needs the scheduler armed before the bag advances."""
    if not init_protocol:
        return False
    if not init_protocol.get("reset_at_playback_start"):
        return False
    return playback_start_acq_s is not None


def init_protocol_uses_pre_resume_reset(
    init_protocol: Optional[Dict[str, Any]],
    *,
    start_paused: bool,
    playback_start_acq_s: Optional[float],
) -> bool:
    """When paused, acknowledge /EKFslam/reset before resume (no clock race)."""
    return bool(
        start_paused
        and init_protocol_forces_start_paused(
            init_protocol, playback_start_acq_s=playback_start_acq_s
        )
    )