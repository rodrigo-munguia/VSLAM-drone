"""LocalSLAM + rosbag2 player lifecycle via ros2 CLI."""
from __future__ import annotations

import time
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Optional

from vslam_replay.operator_settings import LifecycleSettings
from vslam_replay.ros_subprocess import run_ros_cli


@dataclass
class LifecycleOutcome:
    estimator_enabled: bool
    visual_activated: bool
    player_resumed: bool
    init_confirmed: bool
    notes: list[str]


def wait_for_node(
    node_name: str,
    *,
    repo_root: Path,
    env: Dict[str, str],
    timeout_sec: float,
) -> bool:
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        rc, out = run_ros_cli(
            ["ros2", "node", "list", "--no-daemon", "--spin-time", "1.5"],
            repo_root=repo_root,
            env=env,
            timeout_sec=10.0,
        )
        if rc == 0 and node_name in out:
            return True
        time.sleep(0.5)
    return False


def wait_for_clock(
    *,
    repo_root: Path,
    env: Dict[str, str],
    timeout_sec: float,
) -> bool:
    """Wait until /clock exists (player may publish while paused at bag start)."""
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        # Use the replay process's DDS environment, as in wait_for_node.
        rc, out = run_ros_cli(
            ["ros2", "topic", "list", "--no-daemon", "--spin-time", "1.5"],
            repo_root=repo_root,
            env=env,
            timeout_sec=10.0,
        )
        if rc == 0 and "/clock" in out.split():
            return True
        time.sleep(0.4)
    return False


def call_reset(
    *,
    repo_root: Path,
    env: Dict[str, str],
    timeout_sec: float = 45.0,
) -> bool:
    rc, _ = run_ros_cli(
        [
            "ros2",
            "service",
            "call",
            "/EKFslam/reset",
            "std_srvs/srv/Trigger",
            "{}",
        ],
        repo_root=repo_root,
        env=env,
        timeout_sec=timeout_sec,
    )
    return rc == 0


def call_enable(
    enabled: bool,
    *,
    repo_root: Path,
    env: Dict[str, str],
    timeout_sec: float = 45.0,
) -> bool:
    rc, _ = run_ros_cli(
        [
            "ros2",
            "service",
            "call",
            "/EKFslam/enable",
            "std_srvs/srv/SetBool",
            f"{{data: {'true' if enabled else 'false'}}}",
        ],
        repo_root=repo_root,
        env=env,
        timeout_sec=timeout_sec,
    )
    return rc == 0


def call_activate_visual(
    *,
    repo_root: Path,
    env: Dict[str, str],
    timeout_sec: float = 45.0,
) -> bool:
    for service in ("/ekf_run_service", "/EKFslam/ekf_run_service"):
        rc, _ = run_ros_cli(
            [
                "ros2",
                "service",
                "call",
                service,
                "interfaces/srv/SimpleServ",
                "{cmd: 118}",
            ],
            repo_root=repo_root,
            env=env,
            timeout_sec=timeout_sec,
        )
        if rc == 0:
            return True
    return False


def resume_bag_player(
    *,
    repo_root: Path,
    env: Dict[str, str],
    timeout_sec: float,
) -> bool:
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        rc, _ = run_ros_cli(
            [
                "ros2",
                "service",
                "call",
                "/rosbag2_player/resume",
                "rosbag2_interfaces/srv/Resume",
                "{}",
            ],
            repo_root=repo_root,
            env=env,
            timeout_sec=12.0,
        )
        if rc == 0:
            return True
        time.sleep(0.5)
    return False


def wait_for_estimator_init(
    *,
    repo_root: Path,
    env: Dict[str, str],
    timeout_sec: float,
) -> bool:
    """Poll EstimatorReference until valid=true appears once."""
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        rc, out = run_ros_cli(
            [
                "ros2",
                "topic",
                "echo",
                "/EKFslam/estimator_reference",
                "interfaces/msg/EstimatorReference",
                "--once",
            ],
            repo_root=repo_root,
            env=env,
            timeout_sec=min(4.0, max(2.0, deadline - time.monotonic())),
        )
        if rc == 0 and "valid: true" in out.replace(" ", ""):
            return True
        time.sleep(0.5)
    return False


def run_startup_sequence(
    settings: LifecycleSettings,
    *,
    repo_root: Path,
    env: Dict[str, str],
    player_started: bool,
) -> LifecycleOutcome:
    notes: list[str] = []
    if not wait_for_node("/EKFslam", repo_root=repo_root, env=env, timeout_sec=settings.node_wait_timeout_sec):
        notes.append("EKFslam node not visible before timeout")
        return LifecycleOutcome(False, False, False, False, notes)

    if player_started and settings.auto_enable:
        if not wait_for_clock(repo_root=repo_root, env=env, timeout_sec=settings.clock_wait_timeout_sec):
            notes.append("/clock not observed before enable (player may still start)")
        elif not call_enable(True, repo_root=repo_root, env=env):
            notes.append("/EKFslam/enable failed")
            return LifecycleOutcome(False, False, False, False, notes)

    visual = False
    if settings.auto_activate_visual:
        visual = call_activate_visual(repo_root=repo_root, env=env)
        if not visual:
            notes.append("visual activation service failed")

    resumed = False
    if player_started:
        resumed = resume_bag_player(
            repo_root=repo_root, env=env, timeout_sec=settings.player_resume_timeout_sec
        )
        if not resumed:
            notes.append("rosbag2_player/resume failed")

    init_ok = wait_for_estimator_init(
        repo_root=repo_root, env=env, timeout_sec=settings.init_timeout_sec
    )
    if not init_ok:
        notes.append("EstimatorReference valid=true not observed")

    return LifecycleOutcome(
        estimator_enabled=settings.auto_enable,
        visual_activated=visual,
        player_resumed=resumed,
        init_confirmed=init_ok,
        notes=notes,
    )
