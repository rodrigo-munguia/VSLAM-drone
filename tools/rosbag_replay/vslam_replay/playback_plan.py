"""Topic allowlist and ros2 bag play argv construction."""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Sequence

from vslam_replay.bag_io import BagMetadata
from vslam_replay.config_loader import ReplayConfig, StreamSelection


@dataclass(frozen=True)
class PlaybackPlan:
    bag_path: Path
    topics: List[str]
    remaps: List[str]
    rate: float
    publish_clock: bool
    clock_topics_all: bool
    start_paused: bool
    storage_id: str | None
    start_offset_s: float = 0.0

    def bag_play_argv(self) -> List[str]:
        argv = ["ros2", "bag", "play", str(self.bag_path)]
        if self.storage_id:
            argv.extend(["-s", self.storage_id])
        argv.extend(["-r", str(self.rate)])
        if self.start_offset_s > 1e-6:
            argv.extend(["--start-offset", f"{self.start_offset_s:.9f}"])
        # Jazzy ros2 bag play: --topics uses nargs='+' (last flag wins).
        # Repeating `--topics A --topics B` plays only B.
        if self.topics:
            argv.append("--topics")
            argv.extend(self.topics)
        if self.publish_clock:
            if self.clock_topics_all:
                argv.append("--clock-topics-all")
            else:
                argv.append("--clock")
        if self.start_paused:
            argv.append("--start-paused")
        argv.append("--disable-keyboard-controls")
        return argv


def _roles_for_allowlist(cfg: ReplayConfig) -> List[str]:
    roles = cfg.raw.get("playback_allowlist")
    if roles:
        return list(roles)
    return list(cfg.streams.keys())


def build_playback_plan(
    cfg: ReplayConfig,
    meta: BagMetadata,
    bag_path: Path,
    *,
    rate: float,
    publish_clock: bool,
    start_paused: bool,
    extra_bag_topics: Sequence[str],
    start_offset_s: float = 0.0,
) -> PlaybackPlan:
    topics_in_bag = set(meta.topic_map().keys())
    roles = _roles_for_allowlist(cfg)
    topics: List[str] = []

    for role in roles:
        stream = cfg.streams.get(role)
        if stream is None:
            continue
        bag_topic = stream.bag_topic
        if bag_topic not in topics_in_bag:
            raise ValueError(f"playback_allowlist role '{role}' topic {bag_topic} not in bag")
        if bag_topic == "/clock":
            continue
        if bag_topic not in topics:
            topics.append(bag_topic)

    for extra in extra_bag_topics:
        if extra in topics_in_bag and extra not in topics and extra != "/clock":
            topics.append(extra)

    storage = meta.storage_identifier
    return PlaybackPlan(
        bag_path=bag_path,
        topics=sorted(topics),
        remaps=[],
        rate=rate,
        publish_clock=publish_clock,
        clock_topics_all=True,
        start_paused=start_paused,
        storage_id=storage if storage else None,
        start_offset_s=float(start_offset_s),
    )


def estimator_input_topics(cfg: ReplayConfig) -> List[str]:
    """Bag topics remapped into LocalSLAM (excludes evaluation-only streams)."""
    out: List[str] = []
    for stream in cfg.streams.values():
        if stream.remaps_to:
            out.append(stream.remaps_to)
    return sorted(set(out))


def ground_truth_bag_topic(cfg: ReplayConfig) -> str | None:
    gt = cfg.streams.get("ground_truth_odom")
    return gt.bag_topic if gt else None