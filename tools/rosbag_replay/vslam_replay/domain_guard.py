"""Reject replay startup when the selected ROS domain already has replay nodes."""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Sequence, Tuple

from vslam_replay.ros_subprocess import run_ros_cli

CONFLICT_NODE_SUBSTRINGS: Tuple[str, ...] = (
    "/EKFslam",
    "/PLOTscene2",
    "vslam_replay_lifecycle_scheduler",
    "vslam_replay_recorder",
    "vslam_replay_plot_bridge",
    "rosbag2_player",
    "localslam_container",
    "replay_plot2_container",
)

CONFLICT_SERVICE_SUBSTRINGS: Tuple[str, ...] = (
    "/EKFslam/enable",
    "/EKFslam/reset",
    "/ekf_run_service",
)


@dataclass
class DomainOccupancy:
    occupied: bool
    nodes: List[str] = field(default_factory=list)
    services: List[str] = field(default_factory=list)
    conflicts: List[str] = field(default_factory=list)

    def message(self, domain_id: int) -> str:
        lines = [
            f"ROS_DOMAIN_ID={domain_id} already has replay-related nodes or services.",
            "Choose another --ros-domain-id or stop the existing session.",
            "This tool does not terminate pre-existing processes.",
        ]
        if self.conflicts:
            lines.append("Conflicts: " + ", ".join(self.conflicts))
        return "\n".join(lines)


def _lines(text: str) -> List[str]:
    return [ln.strip() for ln in text.splitlines() if ln.strip()]


def _matches(name: str, needles: Sequence[str]) -> bool:
    return any(n in name for n in needles)


def inspect_domain_occupancy(
    *,
    repo_root: Path,
    env: Dict[str, str],
    timeout_sec: float = 8.0,
) -> DomainOccupancy:
    """Single bounded ros2 graph snapshot (process existence is not required)."""
    nodes: List[str] = []
    services: List[str] = []
    spin = min(3.0, max(1.0, timeout_sec / 3.0))
    rc_n, out_n = run_ros_cli(
        ["ros2", "node", "list", "--no-daemon", "--spin-time", f"{spin:.1f}"],
        repo_root=repo_root,
        env=env,
        timeout_sec=timeout_sec,
    )
    if rc_n == 0:
        nodes = _lines(out_n)
    rc_s, out_s = run_ros_cli(
        [
            "ros2",
            "service",
            "list",
            "--no-daemon",
            "--spin-time",
            f"{spin:.1f}",
        ],
        repo_root=repo_root,
        env=env,
        timeout_sec=timeout_sec,
    )
    if rc_s == 0:
        services = _lines(out_s)

    conflicts: List[str] = []
    for n in nodes:
        if _matches(n, CONFLICT_NODE_SUBSTRINGS):
            conflicts.append(n)
    for s in services:
        if _matches(s, CONFLICT_SERVICE_SUBSTRINGS):
            conflicts.append(s)
    # Unique, stable order
    seen = set()
    uniq: List[str] = []
    for c in conflicts:
        if c not in seen:
            seen.add(c)
            uniq.append(c)
    return DomainOccupancy(
        occupied=bool(uniq),
        nodes=nodes,
        services=services,
        conflicts=uniq,
    )
