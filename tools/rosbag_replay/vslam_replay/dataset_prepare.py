"""Explicit dataset preparation: acquisition-timeline storage ordering (REPLAY-B1c)."""
from __future__ import annotations

import hashlib
import json
import shutil
import sqlite3
import tempfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Set, Tuple

from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.utilities import get_message

from vslam_replay.bag_io import load_bag_metadata, open_sequential_reader, stamp_to_ns, stamp_valid
from vslam_replay.config_loader import ReplayConfig, load_replay_config
from vslam_replay.order_policy import topic_priority


@dataclass
class PrepareResult:
    success: bool
    source_bag: str
    output_bag: str
    report_path: Optional[str] = None
    error: Optional[str] = None
    report: Dict[str, Any] = field(default_factory=dict)


def _selected_topics(cfg: ReplayConfig, include_optional_eval: bool = True) -> Tuple[Set[str], Dict[str, str]]:
    topic_to_role: Dict[str, str] = {}
    topics: Set[str] = set()
    for role, sel in cfg.streams.items():
        if not sel.bag_topic:
            continue
        if sel.required or (include_optional_eval and not sel.required):
            topics.add(sel.bag_topic)
            topic_to_role[sel.bag_topic] = role
    topics.add("/tf_static")
    topic_to_role.setdefault("/tf_static", "tf_static")
    return topics, topic_to_role


def _reject_output_exists(output_bag: Path, force: bool) -> None:
    if output_bag.exists():
        if not force:
            raise FileExistsError(
                f"Output bag already exists: {output_bag}. Remove it or pass --force."
            )
        if output_bag.is_dir():
            shutil.rmtree(output_bag)
        else:
            output_bag.unlink()


def _file_sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def prepare_dataset(
    source_bag: str | Path,
    config_path: Path,
    output_bag: str | Path,
    *,
    force: bool = False,
    include_optional_eval: bool = True,
) -> PrepareResult:
    source_bag = Path(source_bag).resolve()
    output_bag = Path(output_bag).resolve()
    cfg = load_replay_config(config_path, bag_override=str(source_bag))
    selected, topic_to_role = _selected_topics(cfg, include_optional_eval)

    try:
        _reject_output_exists(output_bag, force)
    except Exception as e:
        return PrepareResult(False, str(source_bag), str(output_bag), error=str(e))

    meta = load_bag_metadata(source_bag)
    mcap_files = list(source_bag.glob("*.mcap")) if source_bag.is_dir() else []
    source_integrity = {p.name: _file_sha256(p) for p in mcap_files}

    counts_in: Dict[str, int] = {t: 0 for t in selected}
    counts_reject: Dict[str, int] = {}
    acq_min: Optional[int] = None
    acq_max: Optional[int] = None
    rec_min_in: Optional[int] = None
    rec_max_in: Optional[int] = None

    tmp = Path(tempfile.mkdtemp(prefix="vslam_prepare_"))
    db_path = tmp / "index.db"
    conn = sqlite3.connect(str(db_path))
    conn.execute(
        "CREATE TABLE msgs("
        "acq_ns INTEGER, pri INTEGER, seq INTEGER, topic TEXT, type TEXT, data BLOB)"
    )
    conn.execute("CREATE INDEX idx ON msgs(acq_ns, pri, seq)")

    seq_global = 0
    tf_rows: List[Tuple[str, bytes]] = []

    try:
        reader = open_sequential_reader(meta)
        type_cache: Dict[str, Any] = {}
        while reader.has_next():
            topic, raw, record_ns = reader.read_next()
            if topic not in selected:
                continue
            if topic not in meta.topic_map():
                counts_reject[topic] = counts_reject.get(topic, 0) + 1
                continue

            type_name = meta.topic_map()[topic].message_type
            if type_name not in type_cache:
                type_cache[type_name] = get_message(type_name)

            if topic == "/tf_static":
                tf_rows.append((type_name, raw))
                counts_in[topic] = counts_in.get(topic, 0) + 1
                continue

            msg = deserialize_message(raw, type_cache[type_name])
            if not hasattr(msg, "header"):
                counts_reject[topic] = counts_reject.get(topic, 0) + 1
                continue
            if not stamp_valid(msg.header.stamp):
                counts_reject[topic] = counts_reject.get(topic, 0) + 1
                continue

            acq_ns = stamp_to_ns(msg.header.stamp)
            pri = topic_priority(topic, topic_to_role)
            conn.execute(
                "INSERT INTO msgs VALUES (?,?,?,?,?,?)",
                (acq_ns, pri, seq_global, topic, type_name, raw),
            )
            seq_global += 1
            counts_in[topic] = counts_in.get(topic, 0) + 1
            acq_min = acq_ns if acq_min is None else min(acq_min, acq_ns)
            acq_max = acq_ns if acq_max is None else max(acq_max, acq_ns)
            rec_min_in = record_ns if rec_min_in is None else min(rec_min_in, record_ns)
            rec_max_in = record_ns if rec_max_in is None else max(rec_max_in, record_ns)
        conn.commit()

        if acq_min is None:
            conn.close()
            shutil.rmtree(tmp, ignore_errors=True)
            return PrepareResult(
                False,
                str(source_bag),
                str(output_bag),
                error="No valid timestamped messages in selected streams",
            )

        from rosbag2_py import ConverterOptions, SequentialWriter, StorageOptions, TopicMetadata

        output_bag.parent.mkdir(parents=True, exist_ok=True)
        writer = SequentialWriter()
        writer.open(
            StorageOptions(uri=str(output_bag), storage_id="mcap"),
            ConverterOptions("cdr", "cdr"),
        )
        registered: Dict[str, Tuple[int, str]] = {}
        next_id = 0
        counts_out: Dict[str, int] = {}
        rec_min_out: Optional[int] = None
        rec_max_out: Optional[int] = None

        def ensure_topic(tname: str, ttype: str) -> None:
            nonlocal next_id
            if tname in registered:
                return
            next_id += 1
            writer.create_topic(TopicMetadata(next_id, tname, ttype, "cdr"))
            registered[tname] = (next_id, ttype)

        # /tf_static at start of measurement timeline (no long zero pre-roll).
        tf_log_ns = acq_min
        for type_name, raw in tf_rows:
            ensure_topic("/tf_static", type_name)
            writer.write("/tf_static", raw, tf_log_ns)
            counts_out["/tf_static"] = counts_out.get("/tf_static", 0) + 1
            rec_min_out = tf_log_ns if rec_min_out is None else min(rec_min_out, tf_log_ns)
            rec_max_out = tf_log_ns if rec_max_out is None else max(rec_max_out, tf_log_ns)

        cur = conn.execute("SELECT acq_ns, topic, type, data FROM msgs ORDER BY acq_ns, pri, seq")
        for acq_ns, topic, type_name, raw in cur:
            ensure_topic(topic, type_name)
            writer.write(topic, raw, int(acq_ns))
            counts_out[topic] = counts_out.get(topic, 0) + 1
            rec_min_out = acq_ns if rec_min_out is None else min(rec_min_out, acq_ns)
            rec_max_out = acq_ns if rec_max_out is None else max(rec_max_out, acq_ns)

        conn.close()
        shutil.rmtree(tmp, ignore_errors=True)

        report = {
            "contract_version": "vslam-dataset-preparation/1.0.0",
            "source_bag": str(source_bag),
            "prepared_bag": str(output_bag),
            "config": str(config_path.resolve()),
            "selected_topics": sorted(selected),
            "message_counts_source": counts_in,
            "message_counts_prepared": counts_out,
            "rejected_messages": counts_reject,
            "timestamp_policy": {
                "prepared_storage_equals_acquisition_ns": True,
                "header_stamp_preserved": True,
                "no_constant_storage_offset": True,
                "tf_static_log_ns": tf_log_ns,
            },
            "ordering_policy": "global_sort(acq_ns, role_priority, stream_seq)",
            "acquisition_ns": {"min": acq_min, "max": acq_max},
            "storage_ns": {
                "source_min": rec_min_in,
                "source_max": rec_max_in,
                "prepared_min": rec_min_out,
                "prepared_max": rec_max_out,
            },
            "source_mcap_sha256": source_integrity,
            "not_preserved": [
                "original_record_timeline",
                "transport_latency_structure",
                "cross_topic_delivery_order_when_timestamps_equal",
            ],
        }
        if cfg.calibration_manifest:
            report["calibration_manifest"] = str(cfg.calibration_manifest.resolve())

        report_path = output_bag.parent / "preparation_report.json"
        report_path.write_text(json.dumps(report, indent=2), encoding="utf-8")

        for t, n_in in counts_in.items():
            if t == "/tf_static":
                continue
            if counts_out.get(t, 0) != n_in:
                return PrepareResult(
                    False,
                    str(source_bag),
                    str(output_bag),
                    error=f"Count mismatch on {t}: in={n_in} out={counts_out.get(t,0)}",
                    report=report,
                    report_path=str(report_path),
                )

        return PrepareResult(
            True,
            str(source_bag),
            str(output_bag),
            report_path=str(report_path),
            report=report,
        )
    except Exception as e:
        conn.close()
        shutil.rmtree(tmp, ignore_errors=True)
        if output_bag.exists():
            shutil.rmtree(output_bag, ignore_errors=True)
        return PrepareResult(False, str(source_bag), str(output_bag), error=str(e))