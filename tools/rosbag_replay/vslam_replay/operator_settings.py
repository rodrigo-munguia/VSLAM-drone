"""Replay operator settings from YAML + CLI overrides."""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional


@dataclass(frozen=True)
class LifecycleSettings:
    auto_enable: bool = True
    auto_activate_visual: bool = True
    init_timeout_sec: float = 120.0
    node_wait_timeout_sec: float = 90.0
    clock_wait_timeout_sec: float = 30.0
    player_resume_timeout_sec: float = 15.0
    recorded_events_file: Optional[Path] = None
    native_events_file: Optional[Path] = None
    estimation_interval_id: int = 0
    reset_before_start: bool = True
    service_timeout_sec: float = 45.0

    @property
    def use_recorded_schedule(self) -> bool:
        return self.recorded_events_file is not None or self.native_events_file is not None


@dataclass(frozen=True)
class OutputSettings:
    copy_time_diag: bool = True
    record_bag: bool = True


@dataclass(frozen=True)
class PlaybackSettings:
    rate: float
    publish_clock: bool
    start_paused: bool
    ros_domain_id: int
    extra_bag_topics: List[str]
    playback_stop_acq_s: Optional[float] = None
    playback_start_acq_s: Optional[float] = None
    playback_start_offset_s: Optional[float] = None

    @staticmethod
    def from_raw(
        raw: Dict[str, Any],
        rate_override: Optional[float],
        domain_override: Optional[int],
    ) -> "PlaybackSettings":
        replay = raw.get("replay", {}) or {}
        pb = replay.get("playback", {}) or {}
        rate = float(rate_override if rate_override is not None else pb.get("rate", 1.0))
        if rate <= 0.0 or not (rate < float("inf")):
            raise ValueError(f"playback rate must be finite and > 0, got {rate}")
        domain = int(
            domain_override
            if domain_override is not None
            else replay.get("ros_domain_id", 84)
        )
        if domain < 0 or domain > 232:
            raise ValueError(f"ros_domain_id must be in [0, 232], got {domain}")
        extra = list(replay.get("playback_extra_topics") or [])
        if "/tf_static" not in extra:
            extra.append("/tf_static")
        stop_acq = replay.get("playback_stop_acq_s")
        if stop_acq is not None:
            stop_acq = float(stop_acq)
        start_acq = replay.get("playback_start_acq_s")
        if start_acq is not None:
            start_acq = float(start_acq)
        start_off = replay.get("playback_start_offset_s")
        if start_off is not None:
            start_off = float(start_off)
        return PlaybackSettings(
            rate=rate,
            publish_clock=bool(pb.get("publish_clock", True)),
            start_paused=bool(pb.get("start_paused", True)),
            ros_domain_id=domain,
            extra_bag_topics=extra,
            playback_stop_acq_s=stop_acq,
            playback_start_acq_s=start_acq,
            playback_start_offset_s=start_off,
        )


def eval_window_override(raw: Dict[str, Any]) -> tuple[Optional[float], Optional[float]]:
    replay = raw.get("replay", {}) or {}
    ev = replay.get("eval_window_override") or {}
    s, e = ev.get("start_acq_s"), ev.get("stop_acq_s")
    if s is None or e is None:
        return None, None
    return float(s), float(e)


def lifecycle_stop_override(raw: Dict[str, Any]) -> Optional[float]:
    replay = raw.get("replay", {}) or {}
    v = replay.get("lifecycle_stop_acq_s")
    return float(v) if v is not None else None


def bounded_experiment(raw: Dict[str, Any]) -> bool:
    return bool((raw.get("replay", {}) or {}).get("bounded_experiment", False))


def lifecycle_from_raw(
    raw: Dict[str, Any], config_path: Optional[Path] = None
) -> LifecycleSettings:
    est = raw.get("estimator", {}) or {}
    lc = est.get("lifecycle", {}) or {}
    events_path: Optional[Path] = None
    native_events: Optional[Path] = None
    path_raw = lc.get("recorded_events_file") or lc.get("events_file")
    if path_raw:
        from vslam_replay.lifecycle_events import resolve_events_path

        if config_path is None:
            raise ValueError("config_path required when recorded_events_file is set")
        events_path = resolve_events_path(str(path_raw), config_path)
    ds_ev = lc.get("dataset_events_path")
    if lc.get("events_source") == "dataset" and ds_ev:
        p = Path(str(ds_ev)).expanduser()
        if p.is_absolute():
            native_events = p.resolve()
        else:
            from vslam_replay.lifecycle_events import resolve_events_path

            if config_path is None:
                raise ValueError("config_path required for relative dataset_events_path")
            native_events = resolve_events_path(str(ds_ev), config_path)
    interval_id = int(lc.get("estimation_interval_id", 0))
    default_enable = not events_path and not native_events
    default_visual = not events_path and not native_events
    return LifecycleSettings(
        auto_enable=bool(lc.get("auto_enable", default_enable)),
        auto_activate_visual=bool(lc.get("auto_activate_visual", default_visual)),
        init_timeout_sec=float(lc.get("init_timeout_sec", 120.0)),
        node_wait_timeout_sec=float(lc.get("node_wait_timeout_sec", 90.0)),
        clock_wait_timeout_sec=float(lc.get("clock_wait_timeout_sec", 30.0)),
        player_resume_timeout_sec=float(lc.get("player_resume_timeout_sec", 15.0)),
        recorded_events_file=events_path,
        native_events_file=native_events,
        estimation_interval_id=interval_id,
        reset_before_start=bool(lc.get("reset_before_start", True)),
        service_timeout_sec=float(lc.get("service_timeout_sec", 45.0)),
    )


def outputs_from_raw(raw: Dict[str, Any]) -> OutputSettings:
    replay = raw.get("replay", {}) or {}
    out = replay.get("outputs", {}) or {}
    return OutputSettings(
        copy_time_diag=bool(out.get("copy_time_diag", True)),
        record_bag=bool(out.get("record_bag", True)),
    )


def launch_use_sim_time(raw: Dict[str, Any]) -> bool:
    est = raw.get("estimator", {}) or {}
    launch = est.get("launch", {}) or {}
    return bool(launch.get("use_sim_time", True))


def playback_settings_from_raw(
    raw: Dict[str, Any],
    rate_override: Optional[float],
    domain_override: Optional[int],
) -> PlaybackSettings:
    return PlaybackSettings.from_raw(raw, rate_override, domain_override)


def _estimation_window_margins(raw: Dict[str, Any]) -> Optional[tuple[float, float]]:
    replay = raw.get("replay", {}) or {}
    if not bool(replay.get("estimation_window_only", False)):
        return None
    pre = float(replay.get("pre_estimation_s", 2.0))
    post = float(replay.get("post_estimation_s", 1.0))
    if pre < 0.0 or post < 0.0:
        raise ValueError("pre_estimation_s and post_estimation_s must be >= 0")
    return pre, post


def apply_estimation_window_playback(
    raw: Dict[str, Any], config_path: Path
) -> Optional[tuple[float, float]]:
    """Derive playback_start/stop_acq_s from native events.yaml when enabled."""
    margins = _estimation_window_margins(raw)
    if margins is None:
        return None
    pre, post = margins
    replay = raw.setdefault("replay", {})
    if replay.get("playback_start_acq_s") is not None or replay.get(
        "playback_stop_acq_s"
    ) is not None:
        return None
    lc = lifecycle_from_raw(raw, config_path)
    if lc.native_events_file is None:
        raise ValueError(
            "replay.estimation_window_only requires native dataset lifecycle "
            "(estimator.lifecycle.events_source: dataset)"
        )
    from vslam_replay.lifecycle_events import LifecycleEventsError, parse_events_yaml

    try:
        marks = parse_events_yaml(
            lc.native_events_file, interval_id=lc.estimation_interval_id
        )
    except LifecycleEventsError as e:
        raise ValueError(str(e)) from e
    start = max(0.0, marks.start_slam_acq_s - pre)
    stop = marks.stop_slam_acq_s + post
    if stop <= start:
        raise ValueError(
            f"estimation playback window empty: start={start} stop={stop}"
        )
    replay["playback_start_acq_s"] = start
    replay["playback_stop_acq_s"] = stop
    return start, stop