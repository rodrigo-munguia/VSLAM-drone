from __future__ import annotations

from pathlib import Path

import pytest

from vslam_replay.diagnostics import FindingCollector, Severity
from vslam_replay.lifecycle_events import (
    LifecycleEventsError,
    parse_flight_events_csv,
    validate_recorded_lifecycle_for_replay,
)
from vslam_replay.operator_settings import lifecycle_from_raw
from vslam_replay.paths import repo_root


B1_EVENTS = Path(
    "/home/rmung/DEV/projects/uav_accelerator/runtime/slam_runs/reference/"
    "b1-20261202-160304/flight_events.csv"
)


@pytest.fixture
def b1_events_available() -> bool:
    return B1_EVENTS.is_file()


@pytest.mark.skipif(not B1_EVENTS.is_file(), reason="B1 reference flight_events.csv not present")
def test_parse_b1_recorded_events_exact():
    marks = parse_flight_events_csv(B1_EVENTS)
    assert marks.start_slam_acq_s == pytest.approx(96.660288)
    assert marks.stop_slam_acq_s == pytest.approx(307.684317)
    assert marks.start_event_text.startswith("start_slam")
    assert marks.stop_event_text.startswith("stop_slam")


def test_missing_start_slam_rejected(tmp_path: Path):
    path = tmp_path / "events.csv"
    path.write_text("px4_time_us,truth_stamp_s,event\n1,10.0,stop_slam: true\n")
    with pytest.raises(LifecycleEventsError, match="start_slam"):
        parse_flight_events_csv(path)


def test_duplicate_start_slam_rejected(tmp_path: Path):
    path = tmp_path / "events.csv"
    path.write_text(
        "px4_time_us,truth_stamp_s,event\n"
        "1,10.0,start_slam: a\n2,20.0,start_slam: b\n3,30.0,stop_slam: c\n"
    )
    with pytest.raises(LifecycleEventsError, match="ambiguous start_slam"):
        parse_flight_events_csv(path)


def test_duplicate_stop_same_stamp_allowed(tmp_path: Path):
    path = tmp_path / "events.csv"
    path.write_text(
        "px4_time_us,truth_stamp_s,event\n"
        "1,96.660288000,start_slam: no-op\n"
        "2,96.660288000,start_slam: duplicate label ok\n"
        "3,307.684317000,stop_slam\n"
        "4,307.684317000,stop_slam: no-op\n"
    )
    marks = parse_flight_events_csv(path)
    assert marks.start_slam_acq_s == 96.660288
    assert marks.stop_slam_acq_s == 307.684317


def test_stop_before_start_rejected(tmp_path: Path):
    path = tmp_path / "events.csv"
    path.write_text(
        "px4_time_us,truth_stamp_s,event\n"
        "1,40.0,start_slam: a\n2,10.0,stop_slam: b\n"
    )
    with pytest.raises(LifecycleEventsError, match="precede"):
        parse_flight_events_csv(path)


def test_timeline_validation_against_bag_acq():
    from vslam_replay.lifecycle_events import RecordedLifecycleMarks

    m = RecordedLifecycleMarks(
        events_path=Path("x"),
        start_slam_acq_s=96.660288,
        stop_slam_acq_s=307.684317,
        start_event_text="start_slam",
        stop_event_text="stop_slam",
    )
    coll = FindingCollector()
    ok = validate_recorded_lifecycle_for_replay(
        m,
        {"acquisition_first_ns": int(50.164e9), "acquisition_last_ns": int(359.7e9)},
        coll,
    )
    assert ok
    assert not coll.has_fatal


def test_timeline_out_of_span_fatal():
    from vslam_replay.lifecycle_events import RecordedLifecycleMarks

    m = RecordedLifecycleMarks(
        events_path=Path("x"),
        start_slam_acq_s=5.0,
        stop_slam_acq_s=10.0,
        start_event_text="start_slam",
        stop_event_text="stop_slam",
    )
    coll = FindingCollector()
    ok = validate_recorded_lifecycle_for_replay(
        m,
        {"acquisition_first_ns": int(50.164e9), "acquisition_last_ns": int(359.7e9)},
        coll,
    )
    assert not ok
    assert coll.has_fatal


def test_lifecycle_settings_default_disable_when_events_configured(tmp_path: Path):
    cfg = tmp_path / "replay.yaml"
    ev = tmp_path / "flight_events.csv"
    ev.write_text(
        "px4_time_us,truth_stamp_s,event\n1,10.0,start_slam: x\n2,20.0,stop_slam: y\n"
    )
    cfg.write_text(
        f"""
estimator:
  lifecycle:
    recorded_events_file: {ev.name}
"""
    )
    import yaml

    raw = yaml.safe_load(cfg.read_text())
    lc = lifecycle_from_raw(raw, cfg)
    assert lc.use_recorded_schedule
    assert lc.auto_enable is False
    assert lc.auto_activate_visual is False
    assert lc.reset_before_start is True


def test_recorded_events_required_at_preflight_when_configured(tmp_path: Path):
    cfg = tmp_path / "replay.yaml"
    cfg.write_text(
        """
estimator:
  lifecycle:
    recorded_events_file: missing_events.csv
"""
    )
    import yaml

    raw = yaml.safe_load(cfg.read_text())
    lc = lifecycle_from_raw(raw, cfg)
    assert lc.recorded_events_file is not None
    with pytest.raises(LifecycleEventsError):
        parse_flight_events_csv(lc.recorded_events_file)


def test_uav_prepared_yaml_has_recorded_lifecycle():
    import yaml

    path = repo_root() / "tools/rosbag_replay/config/uav_accelerator_b1c_prepared.yaml"
    raw = yaml.safe_load(path.read_text())
    lc = lifecycle_from_raw(raw, path)
    assert lc.use_recorded_schedule
    assert lc.auto_enable is False