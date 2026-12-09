from __future__ import annotations

from pathlib import Path

import pytest

from vslam_replay.operator_settings import (
    apply_estimation_window_playback,
    playback_settings_from_raw,
)


def _events_file(tmp_path: Path) -> Path:
    p = tmp_path / "events.yaml"
    p.write_text(
        """
schema_id: ros2-uav-slam-events/1.0.0
clock_domain: acquisition
events:
  - {time_ns: 1000000000, type: estimation_start, interval_id: 0}
  - {time_ns: 2000000000, type: estimation_stop, interval_id: 0}
""",
        encoding="utf-8",
    )
    return p


def test_estimation_window_derives_acq_bounds(tmp_path: Path):
    events = _events_file(tmp_path)
    raw = {
        "replay": {
            "estimation_window_only": True,
            "pre_estimation_s": 2.0,
            "post_estimation_s": 1.0,
        },
        "estimator": {
            "lifecycle": {
                "events_source": "dataset",
                "dataset_events_path": str(events),
                "estimation_interval_id": 0,
            }
        },
    }
    bounds = apply_estimation_window_playback(raw, tmp_path)
    assert bounds == (0.0, 3.0)
    pb = playback_settings_from_raw(raw, None, None)
    assert pb.playback_start_acq_s == 0.0
    assert pb.playback_stop_acq_s == 3.0


def test_estimation_window_disabled_by_default(tmp_path: Path):
    events = _events_file(tmp_path)
    raw = {
        "estimator": {
            "lifecycle": {
                "events_source": "dataset",
                "dataset_events_path": str(events),
            }
        }
    }
    assert apply_estimation_window_playback(raw, tmp_path) is None
    pb = playback_settings_from_raw(raw, None, None)
    assert pb.playback_start_acq_s is None
    assert pb.playback_stop_acq_s is None


def test_explicit_bounds_not_overridden(tmp_path: Path):
    events = _events_file(tmp_path)
    raw = {
        "replay": {
            "estimation_window_only": True,
            "playback_start_acq_s": 5.0,
            "playback_stop_acq_s": 6.0,
        },
        "estimator": {
            "lifecycle": {
                "events_source": "dataset",
                "dataset_events_path": str(events),
            }
        },
    }
    assert apply_estimation_window_playback(raw, tmp_path) is None
    pb = playback_settings_from_raw(raw, None, None)
    assert pb.playback_start_acq_s == 5.0
    assert pb.playback_stop_acq_s == 6.0


def test_requires_native_events(tmp_path: Path):
    raw = {"replay": {"estimation_window_only": True}}
    with pytest.raises(ValueError, match="native dataset lifecycle"):
        apply_estimation_window_playback(raw, tmp_path)