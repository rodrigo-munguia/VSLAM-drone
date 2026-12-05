"""Parse and validate recorded mission lifecycle events (flight_events.csv)."""
from __future__ import annotations

import csv
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import yaml

from vslam_replay.diagnostics import Finding, FindingCollector, Severity
from vslam_replay.dataset_v1 import EVENTS_SCHEMA, _sorted_events


class LifecycleEventsError(ValueError):
    pass


@dataclass(frozen=True)
class RecordedLifecycleMarks:
    events_path: Path
    start_slam_acq_s: float
    stop_slam_acq_s: float
    start_event_text: str
    stop_event_text: str


def resolve_events_path(raw_path: str, config_path: Path) -> Path:
    p = Path(raw_path).expanduser()
    if not p.is_absolute():
        p = (config_path.parent / p).resolve()
    return p


def parse_flight_events_csv(path: Path) -> RecordedLifecycleMarks:
    if not path.is_file():
        raise LifecycleEventsError(f"lifecycle events file not found: {path}")

    with path.open(encoding="utf-8", newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise LifecycleEventsError(f"lifecycle events file is empty: {path}")

    required_cols = {"event", "truth_stamp_s"}
    if not required_cols.issubset(rows[0].keys()):
        raise LifecycleEventsError(
            f"lifecycle events missing columns {required_cols}; got {list(rows[0].keys())}"
        )

    def stamped_rows() -> List[dict]:
        out: List[dict] = []
        for i, row in enumerate(rows, start=2):
            ts = (row.get("truth_stamp_s") or "").strip()
            if not ts:
                continue
            try:
                float(ts)
            except ValueError as e:
                raise LifecycleEventsError(
                    f"invalid truth_stamp_s on line {i}: {ts!r}"
                ) from e
            out.append(row)
        return out

    stamped = stamped_rows()
    starts = [r for r in stamped if str(r["event"]).startswith("start_slam")]
    stops = [r for r in stamped if str(r["event"]).startswith("stop_slam")]
    if not starts:
        raise LifecycleEventsError("no start_slam event with truth_stamp_s")
    if not stops:
        raise LifecycleEventsError("no stop_slam event with truth_stamp_s")

    def _unique_stamp(rows: List[dict], label: str) -> tuple[float, str]:
        stamps = {float(r["truth_stamp_s"]) for r in rows}
        if len(stamps) != 1:
            raise LifecycleEventsError(
                f"ambiguous {label}: {len(rows)} events with {len(stamps)} distinct "
                f"truth_stamp_s values"
            )
        row = rows[0]
        return float(row["truth_stamp_s"]), str(row["event"])

    start_s, start_ev = _unique_stamp(starts, "start_slam")
    stop_s, stop_ev = _unique_stamp(stops, "stop_slam")
    if not (start_s < stop_s):
        raise LifecycleEventsError(
            f"start_slam ({start_s}) must precede stop_slam ({stop_s})"
        )

    return RecordedLifecycleMarks(
        events_path=path,
        start_slam_acq_s=start_s,
        stop_slam_acq_s=stop_s,
        start_event_text=start_ev,
        stop_event_text=stop_ev,
    )


def acquisition_span_seconds(clock_summary: Dict[str, Any]) -> Optional[Tuple[float, float]]:
    acq_min = clock_summary.get("acquisition_first_ns")
    acq_max = clock_summary.get("acquisition_last_ns")
    if acq_min is None or acq_max is None:
        return None
    return float(acq_min) * 1e-9, float(acq_max) * 1e-9


def validate_marks_in_timeline(
    marks: RecordedLifecycleMarks,
    acq_min_s: float,
    acq_max_s: float,
    *,
    margin_s: float = 0.001,
) -> None:
    if marks.start_slam_acq_s < acq_min_s - margin_s or marks.start_slam_acq_s > acq_max_s + margin_s:
        raise LifecycleEventsError(
            f"start_slam {marks.start_slam_acq_s} outside bag acquisition "
            f"[{acq_min_s}, {acq_max_s}]"
        )
    if marks.stop_slam_acq_s < acq_min_s - margin_s or marks.stop_slam_acq_s > acq_max_s + margin_s:
        raise LifecycleEventsError(
            f"stop_slam {marks.stop_slam_acq_s} outside bag acquisition "
            f"[{acq_min_s}, {acq_max_s}]"
        )


def validate_recorded_lifecycle_for_replay(
    marks: RecordedLifecycleMarks,
    clock_summary: Dict[str, Any],
    collector: FindingCollector,
    *,
    role: str = "lifecycle.recorded_events",
) -> bool:
    span = acquisition_span_seconds(clock_summary)
    if span is None:
        collector.add(
            Finding(
                Severity.FATAL,
                role,
                "Cannot validate lifecycle events without bag acquisition span",
                hint="Run full-streaming bag validation first",
            )
        )
        return False
    acq_min_s, acq_max_s = span
    try:
        validate_marks_in_timeline(marks, acq_min_s, acq_max_s)
    except LifecycleEventsError as e:
        collector.add(Finding(Severity.FATAL, role, str(e)))
        return False
    collector.add(
        Finding(
            Severity.INFO,
            role,
            (
                f"Recorded lifecycle OK: start_slam={marks.start_slam_acq_s} "
                f"stop_slam={marks.stop_slam_acq_s} "
                f"(bag acq [{acq_min_s}, {acq_max_s}])"
            ),
        )
    )
    return True


def parse_events_yaml(path: Path, *, interval_id: int = 0) -> RecordedLifecycleMarks:
    if not path.is_file():
        raise LifecycleEventsError(f"events file not found: {path}")
    with path.open(encoding="utf-8") as f:
        doc = yaml.safe_load(f)
    if not isinstance(doc, dict):
        raise LifecycleEventsError(f"events root must be mapping: {path}")
    if doc.get("schema_id") != EVENTS_SCHEMA:
        raise LifecycleEventsError(
            f"events schema_id must be {EVENTS_SCHEMA}, got {doc.get('schema_id')!r}"
        )
    events = _sorted_events(doc)
    start_ns: Optional[int] = None
    stop_ns: Optional[int] = None
    for ev in events:
        if int(ev.get("interval_id", -1)) != interval_id:
            continue
        typ = str(ev.get("type"))
        tn = ev.get("time_ns")
        if not isinstance(tn, int):
            raise LifecycleEventsError(f"event {typ} requires integer time_ns")
        if typ == "estimation_start":
            start_ns = tn
        elif typ == "estimation_stop":
            stop_ns = tn
    if start_ns is None:
        raise LifecycleEventsError(f"no estimation_start for interval_id={interval_id}")
    if stop_ns is None:
        raise LifecycleEventsError(f"no estimation_stop for interval_id={interval_id}")
    if stop_ns < start_ns:
        raise LifecycleEventsError("estimation_stop before estimation_start")
    start_s = start_ns * 1e-9
    stop_s = stop_ns * 1e-9
    return RecordedLifecycleMarks(
        events_path=path,
        start_slam_acq_s=start_s,
        stop_slam_acq_s=stop_s,
        start_event_text=f"estimation_start interval_id={interval_id}",
        stop_event_text=f"estimation_stop interval_id={interval_id}",
    )


def lifecycle_marks_from_config(
    raw: Dict[str, Any], config_path: Path
) -> Optional[RecordedLifecycleMarks]:
    est = raw.get("estimator", {}) or {}
    lc = est.get("lifecycle", {}) or {}
    path_raw = lc.get("recorded_events_file") or lc.get("events_file")
    if not path_raw:
        return None
    path = resolve_events_path(str(path_raw), config_path)
    return parse_flight_events_csv(path)