"""ROS 2 UAV SLAM dataset contract v1.0 — package load, manifest resolution, contract preflight."""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import yaml

from vslam_replay.camera_cal import Intrinsics, intrinsics_equal, map_camera_info
from vslam_replay.config_loader import ReplayConfig, StreamSelection, load_replay_config
from vslam_replay.contract import STREAM_TYPES
from vslam_replay.diagnostics import Finding, FindingCollector, Severity
from vslam_replay.extrinsic_conversion import mono_cam_params_from_tf, params_match_tf_manifest
from vslam_replay.extrinsic_conversion import quat_xyzw_to_rot

DATASET_SCHEMA = "ros2-uav-slam-dataset/1.0.0"
CALIBRATION_SCHEMA = "ros2-uav-slam-calibration/1.0.0"
EVENTS_SCHEMA = "ros2-uav-slam-events/1.0.0"

# Contract sensor role → replay operator stream key (legacy names).
V1_ROLE_TO_STREAM: Dict[str, str] = {
    "monocular_camera": "monocular_camera",
    "camera_info": "camera_calibration",
    "attitude": "imu_attitude",
    "raw_imu": "raw_imu",
    "downward_range": "downward_range",
    "relative_altitude": "altitude_relative",
    "fluid_pressure": "fluid_pressure",
    "ground_truth_odometry": "ground_truth_odom",
    "ground_truth_point": "ground_truth_point",
    "tf_static": "tf_static",
}

DEFAULT_REMAPS: Dict[str, str] = {
    "external_navigation_xy": "/EKFslam/external_position_xy",
    "monocular_camera": "/EKFslam/image",
    "camera_calibration": "/EKFslam/camera_info",
    "imu_attitude": "/EKFslam/imu",
    "downward_range": "/EKFslam/downward_range",
    "altitude_relative": "/EKFslam/altitude",
    "fluid_pressure": "/EKFslam/fluid_pressure",
}

EVENT_TYPE_RANK = {
    "takeoff_start": 0,
    "altitude_reached": 1,
    "hover_established": 2,
    "estimation_start": 3,
    "mission_start": 4,
    "estimation_stop": 5,
    "landing_start": 6,
    "landing_complete": 7,
}

RECV_HEADER_MEDIAN_MIN_S = -0.05
RECV_HEADER_MEDIAN_MAX_S = 2.0
REORDER_WARN_NS = int(50e6)
CLOCK_RESET_FATAL_NS = int(1e9)


@dataclass
class NativeDatasetPackage:
    root: Path
    manifest: Dict[str, Any]
    calibration: Dict[str, Any]
    events: Optional[Dict[str, Any]]
    bag_path: Path

    @property
    def dataset_id(self) -> str:
        return str(self.manifest.get("dataset_id", self.root.name))

    def sensor_by_id(self, sensor_id: str) -> Optional[Dict[str, Any]]:
        for s in self.manifest.get("sensors", []) or []:
            if str(s.get("id")) == sensor_id:
                return s
        return None

    def sensors_by_role(self, role: str) -> List[Dict[str, Any]]:
        return [s for s in self.manifest.get("sensors", []) or [] if s.get("role") == role]


class DatasetV1Error(ValueError):
    pass


def _load_yaml(path: Path) -> Dict[str, Any]:
    with open(path, encoding="utf-8") as f:
        data = yaml.safe_load(f)
    if not isinstance(data, dict):
        raise DatasetV1Error(f"YAML root must be a mapping: {path}")
    return data


def load_native_package(dataset_root: str | Path) -> NativeDatasetPackage:
    root = Path(dataset_root).expanduser().resolve()
    manifest_path = root / "dataset.yaml"
    if not manifest_path.is_file():
        raise DatasetV1Error(f"missing dataset.yaml under {root}")
    manifest = _load_yaml(manifest_path)
    bag_rel = (manifest.get("bag") or {}).get("path", "bag")
    bag_path = (root / str(bag_rel)).resolve()
    if not bag_path.exists():
        raise DatasetV1Error(f"bag path does not exist: {bag_path}")
    cal_rel = manifest.get("calibration")
    if not cal_rel:
        raise DatasetV1Error("dataset.yaml missing calibration path")
    cal_path = (root / str(cal_rel)).resolve()
    if not cal_path.is_file():
        raise DatasetV1Error(f"missing calibration file: {cal_path}")
    calibration = _load_yaml(cal_path)
    events = None
    ev_rel = manifest.get("events")
    if ev_rel:
        ev_path = (root / str(ev_rel)).resolve()
        if not ev_path.is_file():
            raise DatasetV1Error(f"events path missing: {ev_path}")
        events = _load_yaml(ev_path)
    return NativeDatasetPackage(
        root=root,
        manifest=manifest,
        calibration=calibration,
        events=events,
        bag_path=bag_path,
    )


def resolve_bag_uri(package: NativeDatasetPackage) -> str:
    return str(package.bag_path)


def _quat_norm(q: Tuple[float, float, float, float]) -> float:
    return math.sqrt(sum(x * x for x in q))


def _t_parent_child_block(sensor_cal: Dict[str, Any]) -> Tuple[Tuple[float, float, float], Tuple[float, float, float, float]]:
    tf = sensor_cal.get("T_parent_child") or {}
    t = tf.get("translation_m") or [0, 0, 0]
    q = tf.get("rotation_xyzw") or [0, 0, 0, 1]
    return (
        (float(t[0]), float(t[1]), float(t[2])),
        (float(q[0]), float(q[1]), float(q[2]), float(q[3])),
    )


def extrinsics_from_v1_camera(sensor_cal: Dict[str, Any]) -> Dict[str, float]:
    trans, quat = _t_parent_child_block(sensor_cal)
    if _quat_norm(quat) < 1e-9:
        raise DatasetV1Error("invalid camera quaternion")
    return mono_cam_params_from_tf(trans, quat)


def intrinsics_from_v1_camera(sensor_cal: Dict[str, Any]) -> Intrinsics:
    w = int(sensor_cal["width"])
    h = int(sensor_cal["height"])
    d = list(sensor_cal.get("D") or [])
    while len(d) < 5:
        d.append(0.0)
    return Intrinsics(
        width=w,
        height=h,
        fc_u=float(sensor_cal["fx"]),
        fc_v=float(sensor_cal["fy"]),
        cc_u=float(sensor_cal["cx"]),
        cc_v=float(sensor_cal["cy"]),
        alpha_c=0.0,
        distortions=d[:5],
        optical_frame=str(sensor_cal.get("optical_frame", "camera_optical")),
        image_path=str(sensor_cal.get("image_geometry", "raw")),
    )


def _sorted_events(events_doc: Dict[str, Any]) -> List[Dict[str, Any]]:
    raw = list(events_doc.get("events") or [])

    def sort_key(ev: Dict[str, Any]) -> Tuple:
        t = int(ev.get("time_ns", 0))
        typ = str(ev.get("type", ""))
        rank = EVENT_TYPE_RANK.get(typ, 100 if typ.startswith("x_") else 50)
        iid = int(ev.get("interval_id", 0))
        return (t, rank, iid)

    return sorted(raw, key=sort_key)


def validate_events_document(
    events_doc: Dict[str, Any],
    acquisition_name: str,
    coll: FindingCollector,
    *,
    acq_min_ns: Optional[int] = None,
    acq_max_ns: Optional[int] = None,
) -> List[Dict[str, Any]]:
    if events_doc.get("schema_id") != EVENTS_SCHEMA:
        coll.add(
            Finding(
                Severity.FATAL,
                "V1_EVENTS_SCHEMA",
                f"events schema_id must be {EVENTS_SCHEMA}",
            )
        )
        return []
    if str(events_doc.get("clock_domain")) != acquisition_name:
        coll.add(
            Finding(
                Severity.FATAL,
                "V1_EVENTS_CLOCK",
                f"events clock_domain must equal {acquisition_name!r}",
            )
        )
    events = list(events_doc.get("events") or [])
    if not events:
        coll.add(Finding(Severity.FATAL, "V1_EVENTS_EMPTY", "events list is empty"))
        return []
    sorted_ev = _sorted_events(events_doc)
    file_order = [int(e.get("time_ns", 0)) for e in events]
    canon_order = [int(e.get("time_ns", 0)) for e in sorted_ev]
    if file_order != canon_order and file_order != sorted(file_order):
        # Only WARN if not already in canonical order
        pairs_file = [(int(e.get("time_ns", 0)), str(e.get("type"))) for e in events]
        pairs_canon = [(int(e.get("time_ns", 0)), str(e.get("type"))) for e in sorted_ev]
        if pairs_file != pairs_canon:
            coll.add(
                Finding(
                    Severity.WARNING,
                    "V1_EVENTS_ORDER",
                    "events.yaml is not in canonical sort order (time_ns, type rank, interval_id)",
                )
            )
    intervals: Dict[int, Dict[str, int]] = {}
    for ev in sorted_ev:
        typ = str(ev.get("type"))
        if "time_s" in ev:
            coll.add(
                Finding(
                    Severity.FATAL,
                    "V1_EVENTS_TIME_UNIT",
                    f"event type {typ} uses time_s; integer time_ns required",
                )
            )
        tn = ev.get("time_ns")
        if not isinstance(tn, int):
            coll.add(
                Finding(
                    Severity.FATAL,
                    "V1_EVENTS_TIME_NS",
                    f"event {typ} time_ns must be integer nanoseconds, got {tn!r}",
                )
            )
            continue
        if tn < 0:
            coll.add(Finding(Severity.FATAL, "V1_EVENTS_TIME_NS", f"negative time_ns for {typ}"))
        if typ.startswith("x_"):
            continue
        if typ not in EVENT_TYPE_RANK and typ not in ("estimation_start", "estimation_stop"):
            coll.add(
                Finding(Severity.WARNING, "V1_EVENTS_UNKNOWN", f"unknown event type {typ!r}")
            )
        if typ in ("estimation_start", "estimation_stop"):
            iid = ev.get("interval_id")
            if not isinstance(iid, int):
                coll.add(
                    Finding(
                        Severity.FATAL,
                        "V1_EVENTS_INTERVAL",
                        f"{typ} missing integer interval_id",
                    )
                )
                continue
            bucket = intervals.setdefault(iid, {})
            bucket[typ] = tn
    starts = sorted((v["estimation_start"], i) for i, v in intervals.items() if "estimation_start" in v)
    for iid, bucket in intervals.items():
        if "estimation_start" not in bucket or "estimation_stop" not in bucket:
            coll.add(
                Finding(
                    Severity.FATAL,
                    "V1_EVENTS_PAIR",
                    f"interval_id {iid} missing start or stop",
                )
            )
            continue
        if bucket["estimation_stop"] < bucket["estimation_start"]:
            coll.add(
                Finding(
                    Severity.FATAL,
                    "V1_EVENTS_INTERVAL",
                    f"interval {iid} stop before start",
                )
            )
    for j in range(1, len(starts)):
        prev_stop = intervals[starts[j - 1][1]]["estimation_stop"]
        if starts[j][0] < prev_stop:
            coll.add(
                Finding(
                    Severity.FATAL,
                    "V1_EVENTS_OVERLAP",
                    "estimation intervals overlap",
                )
            )
    margin = int(1e6)
    if acq_min_ns is not None and acq_max_ns is not None:
        for ev in sorted_ev:
            tn = int(ev.get("time_ns", 0))
            if tn < acq_min_ns - margin or tn > acq_max_ns + margin:
                coll.add(
                    Finding(
                        Severity.FATAL,
                        "V1_EVENTS_SPAN",
                        f"event {ev.get('type')} at {tn} outside acquisition span",
                    )
                )
    return sorted_ev


def manifest_preflight(package: NativeDatasetPackage, coll: FindingCollector) -> None:
    m = package.manifest
    if m.get("schema_id") != DATASET_SCHEMA:
        coll.add(
            Finding(
                Severity.FATAL,
                "V1_SCHEMA",
                f"schema_id must be {DATASET_SCHEMA}, got {m.get('schema_id')!r}",
            )
        )
    for rel_key in ("bag", "calibration"):
        val = m.get(rel_key)
        if isinstance(val, dict):
            p = val.get("path")
        else:
            p = val
        if p and str(p).startswith("/"):
            coll.add(
                Finding(
                    Severity.FATAL,
                    "V1_ABSOLUTE_PATH",
                    f"absolute path in manifest for {rel_key}",
                )
            )
    ev = m.get("events")
    if ev and str(ev).startswith("/"):
        coll.add(Finding(Severity.FATAL, "V1_ABSOLUTE_PATH", "absolute events path"))
    cal = package.calibration
    if cal.get("schema_id") != CALIBRATION_SCHEMA:
        coll.add(
            Finding(
                Severity.FATAL,
                "V1_CAL_SCHEMA",
                f"calibration schema_id must be {CALIBRATION_SCHEMA}",
            )
        )


def validate_calibration_consistency(
    package: NativeDatasetPackage,
    coll: FindingCollector,
    *,
    camera_sensor_id: Optional[str] = None,
    range_sensor_id: Optional[str] = None,
) -> Dict[str, Any]:
    """Validate file calibration; return summary including extrinsics for selected camera."""
    summary: Dict[str, Any] = {}
    cal = package.calibration
    sensors_cal = cal.get("sensors") or {}
    if camera_sensor_id:
        sc = sensors_cal.get(camera_sensor_id)
        if not sc:
            coll.add(
                Finding(
                    Severity.FATAL,
                    "V1_CAL_REF",
                    f"calibration_ref {camera_sensor_id} missing in calibration.yaml",
                )
            )
        else:
            try:
                ext = extrinsics_from_v1_camera(sc)
                summary["v1_extrinsics"] = ext
                summary["v1_intrinsics_file"] = intrinsics_from_v1_camera(sc).__dict__
                geom = str(sc.get("image_geometry", "raw"))
                if geom not in ("raw", "rectified"):
                    coll.add(
                        Finding(Severity.FATAL, "V1_CAL_GEOM", f"unsupported image_geometry {geom}")
                    )
            except (KeyError, DatasetV1Error, ValueError) as e:
                coll.add(Finding(Severity.FATAL, "V1_CAL_CAMERA", str(e)))
    if range_sensor_id:
        rc = sensors_cal.get(range_sensor_id)
        if rc:
            summary["range_min_m"] = float(rc.get("min_range_m", 0))
            summary["range_max_m"] = float(rc.get("max_range_m", 0))
            axis = rc.get("axis_in_sensor") or [0, 0, 1]
            summary["range_axis"] = axis
            if camera_sensor_id and camera_sensor_id in sensors_cal:
                cam_t, cam_q = _t_parent_child_block(sensors_cal[camera_sensor_id])
                rng_t, rng_q = _t_parent_child_block(rc)
                if cam_t != rng_t or cam_q != rng_q:
                    coll.add(
                        Finding(
                            Severity.FATAL,
                            "V1_RANGE_MOUNT",
                            "range T_parent_child does not match paired camera",
                        )
                    )
    return summary


def validate_clock_recv_header(
    timing_stats: Dict[str, Any],
    clock_manifest: Dict[str, Any],
    coll: FindingCollector,
) -> None:
    relation = (clock_manifest.get("bag_storage") or {}).get(
        "relation_to_acquisition", "transport_delay"
    )
    medians: List[float] = []
    for topic, td in timing_stats.items():
        if topic == "/tf_static":
            continue
        mean_off = td.get("record_offset_mean_ns")
        if mean_off is None:
            continue
        medians.append(float(mean_off) * 1e-9)
        coll.add(
            Finding(
                Severity.INFO,
                "V1_RECV_HEADER",
                f"{topic}: mean(recv-header)={float(mean_off)*1e-6:.2f} ms",
                topic=topic,
            )
        )
    if not medians:
        coll.add(
            Finding(
                Severity.WARNING,
                "V1_CLOCK_OFFSET",
                "No recv-header offsets computed for advertised streams",
            )
        )
        return
    median_s = sorted(medians)[len(medians) // 2]
    if relation == "copied_from_header" and abs(median_s) > 0.001:
        coll.add(
            Finding(
                Severity.FATAL,
                "V1_CLOCK_OFFSET",
                f"copied_from_header but median recv-header={median_s:.4f}s",
            )
        )
    elif median_s < RECV_HEADER_MEDIAN_MIN_S or median_s > RECV_HEADER_MEDIAN_MAX_S:
        coll.add(
            Finding(
                Severity.FATAL,
                "V1_CLOCK_OFFSET",
                f"median recv-header {median_s:.4f}s outside "
                f"[{RECV_HEADER_MEDIAN_MIN_S}, {RECV_HEADER_MEDIAN_MAX_S}]",
            )
        )


def apply_v1_stamp_integrity_rules(
    timing: Dict[str, Any],
    coll: FindingCollector,
    *,
    role_by_topic: Dict[str, str],
) -> None:
    """Contract §7.4 backward stamp classification."""
    for topic, stats in timing.items():
        role = role_by_topic.get(topic, "")
        if role == "tf_static":
            continue
        td = stats.to_dict() if hasattr(stats, "to_dict") else stats
        bw = int(td.get("max_backward_delta_ns") or 0)
        count = int(td.get("backward_timestamps") or 0)
        if count == 0:
            continue
        if bw >= CLOCK_RESET_FATAL_NS:
            coll.add(
                Finding(
                    Severity.FATAL,
                    "V1_STAMP_RESET",
                    f"{count} backward stamps, max jump {bw/1e6:.1f} ms",
                    topic=topic,
                )
            )
        elif bw < REORDER_WARN_NS:
            coll.add(
                Finding(
                    Severity.WARNING,
                    "V1_STAMP_REORDER",
                    f"{count} isolated backward stamp(s), max {bw/1e6:.2f} ms",
                    topic=topic,
                )
            )
        else:
            coll.add(
                Finding(
                    Severity.FATAL,
                    "V1_STAMP_RESET",
                    f"backward stamp jump {bw/1e6:.1f} ms on {topic}",
                    topic=topic,
                )
            )


def build_streams_from_native(
    package: NativeDatasetPackage,
    sensor_ids: Dict[str, str],
    remaps: Optional[Dict[str, str]] = None,
) -> Dict[str, StreamSelection]:
    """sensor_ids keys are replay stream keys (monocular_camera, imu_attitude, ...)."""
    rem = {**DEFAULT_REMAPS, **(remaps or {})}
    streams: Dict[str, StreamSelection] = {}
    for stream_key, sensor_id in sensor_ids.items():
        sensor = package.sensor_by_id(sensor_id)
        if sensor is None:
            raise DatasetV1Error(f"sensor id {sensor_id!r} not in manifest")
        role = str(sensor.get("role"))
        expected_stream = V1_ROLE_TO_STREAM.get(role)
        if expected_stream != stream_key and not (
            stream_key == "camera_calibration" and role == "camera_info"
        ):
            raise DatasetV1Error(
                f"sensor {sensor_id} role {role} does not match stream key {stream_key}"
            )
        msg_type = str(sensor.get("type") or STREAM_TYPES.get(stream_key, ""))
        if not msg_type:
            raise DatasetV1Error(f"no message type for {stream_key}")
        required = stream_key != "ground_truth_odom"
        streams[stream_key] = StreamSelection(
            role=stream_key,
            bag_topic=str(sensor["topic"]),
            message_type=msg_type,
            required=required,
            remaps_to=rem.get(stream_key),
        )
    return streams


@dataclass
class NativeReplayBundle:
    package: NativeDatasetPackage
    config: ReplayConfig
    sensor_ids: Dict[str, str] = field(default_factory=dict)


def load_native_replay_bundle(
    dataset_root: str | Path,
    operator_config: Optional[Path] = None,
    *,
    bag_override: Optional[str] = None,
) -> NativeReplayBundle:
    package = load_native_package(dataset_root)
    bag = bag_override or resolve_bag_uri(package)
    if operator_config is None:
        raise DatasetV1Error("operator --config required for consumer profile")
    cfg = load_replay_config(operator_config, bag_override=bag)
    native = (cfg.raw.get("native_dataset") or {})
    sensor_ids = dict(native.get("sensor_ids") or {})
    if not sensor_ids:
        raise DatasetV1Error("operator config missing native_dataset.sensor_ids")
    streams = build_streams_from_native(package, sensor_ids, native.get("remaps"))
    extra_streams = native.get("extra_streams") or {}
    for stream_key, spec in extra_streams.items():
        if not isinstance(spec, dict):
            raise DatasetV1Error(f"native_dataset.extra_streams.{stream_key} must be a mapping")
        bag_topic = str(spec.get("bag_topic", ""))
        if not bag_topic:
            raise DatasetV1Error(f"extra_streams.{stream_key}: bag_topic required")
        msg_type = str(spec.get("message_type") or STREAM_TYPES.get(stream_key, ""))
        if not msg_type:
            raise DatasetV1Error(f"extra_streams.{stream_key}: message_type required")
        rem = dict(DEFAULT_REMAPS, **(native.get("remaps") or {}))
        streams[stream_key] = StreamSelection(
            role=stream_key,
            bag_topic=bag_topic,
            message_type=msg_type,
            required=bool(spec.get("required", True)),
            remaps_to=spec.get("remaps_to") or rem.get(stream_key),
        )
    cfg.streams = streams
    cfg.bag_uri = bag
    cfg.dataset_package_root = package.root
    cfg.v1_manifest = package.manifest
    cfg.v1_calibration_path = package.root / str(package.manifest.get("calibration"))
    cfg.v1_events_path = (
        (package.root / str(package.manifest["events"])).resolve()
        if package.manifest.get("events")
        else None
    )
    cam_id = sensor_ids.get("monocular_camera")
    if cam_id:
        sc = (package.calibration.get("sensors") or {}).get(cam_id)
        if sc:
            cfg.v1_extrinsics = extrinsics_from_v1_camera(sc)
            cfg.v1_range_limits = None
    rng_id = sensor_ids.get("downward_range")
    if rng_id:
        rc = (package.calibration.get("sensors") or {}).get(rng_id)
        if rc:
            cfg.v1_range_limits = (
                float(rc.get("min_range_m", 0.1)),
                float(rc.get("max_range_m", 150.0)),
            )
    cfg.native_v1 = True
    return NativeReplayBundle(package=package, config=cfg, sensor_ids=sensor_ids)


def streams_for_contract_validation(package: NativeDatasetPackage) -> Dict[str, StreamSelection]:
    """One replay stream key per v1 role; includes all distinct advertised modalities."""
    streams: Dict[str, StreamSelection] = {}
    for sensor in package.manifest.get("sensors") or []:
        role = str(sensor.get("role"))
        stream_key = V1_ROLE_TO_STREAM.get(role)
        if stream_key is None:
            continue
        if stream_key in streams and stream_key not in (
            "monocular_camera",
            "camera_calibration",
        ):
            continue
        if stream_key == "tf_static":
            continue
        if stream_key in streams and stream_key in ("monocular_camera", "camera_calibration"):
            # Include every camera + camera_info pair for multi-camera packages.
            stream_key = f"{stream_key}__{sensor.get('id')}"
        msg_type = str(sensor.get("type"))
        base_role = stream_key.split("__", 1)[0]
        streams[stream_key] = StreamSelection(
            role=base_role,
            bag_topic=str(sensor["topic"]),
            message_type=msg_type,
            required=base_role not in ("ground_truth_odom", "ground_truth_point", "fluid_pressure"),
            remaps_to=DEFAULT_REMAPS.get(base_role),
        )
    return streams


def validate_manifest_sensor_ids(package: NativeDatasetPackage, sensor_ids: Dict[str, str], coll: FindingCollector) -> None:
    for stream_key, sid in sensor_ids.items():
        s = package.sensor_by_id(sid)
        if s is None:
            coll.add(
                Finding(
                    Severity.FATAL,
                    "V1_SENSOR_ID",
                    f"unknown sensor id {sid!r} for stream {stream_key}",
                )
            )
        else:
            coll.add(
                Finding(
                    Severity.INFO,
                    "V1_SENSOR_SELECT",
                    f"{stream_key} ← {sid} topic {s.get('topic')}",
                )
            )


def validate_native_dataset(
    package: NativeDatasetPackage,
    cfg: ReplayConfig,
    *,
    output_dir: Optional[Path] = None,
) -> "ValidationResult":
    from vslam_replay.validator import validate_dataset

    coll = FindingCollector()
    manifest_preflight(package, coll)
    validate_manifest_sensor_ids(
        package,
        (cfg.raw.get("native_dataset") or {}).get("sensor_ids") or {},
        coll,
    )
    cam_id = (cfg.raw.get("native_dataset") or {}).get("sensor_ids", {}).get(
        "monocular_camera"
    )
    rng_id = (cfg.raw.get("native_dataset") or {}).get("sensor_ids", {}).get(
        "downward_range"
    )
    cal_sum = validate_calibration_consistency(
        package, coll, camera_sensor_id=cam_id, range_sensor_id=rng_id
    )
    if coll.has_fatal:
        from vslam_replay.validator import ValidationResult

        return ValidationResult(
            success=False,
            bag_uri=str(package.bag_path),
            profile=cfg.dataset_profile,
            collector=coll,
        )
    result = validate_dataset(package.bag_path, cfg, output_dir=output_dir)
    for f in coll.findings:
        result.collector.add(f)
    role_by_topic = {sel.bag_topic: sel.role for sel in cfg.streams.values()}
    apply_v1_stamp_integrity_rules(result.timing, result.collector, role_by_topic=role_by_topic)
    legacy_bw = [f for f in result.collector.findings if f.code == "STAMP_BACKWARD"]
    for f in legacy_bw:
        result.collector.findings.remove(f)
    timing_dict = {t: s.to_dict() for t, s in result.timing.items()}
    validate_clock_recv_header(
        timing_dict, package.manifest.get("clock") or {}, result.collector
    )
    if package.events:
        validate_events_document(
            package.events,
            str((package.manifest.get("clock") or {}).get("acquisition", {}).get("name", "acquisition")),
            result.collector,
            acq_min_ns=result.clock_summary.get("acquisition_first_ns"),
            acq_max_ns=result.clock_summary.get("acquisition_last_ns"),
        )
    if cfg.native_v1 and cfg.v1_extrinsics and output_dir and not result.collector.has_fatal:
        from vslam_replay.effective_yaml import write_effective_localslam_yaml
        from vslam_replay.camera_cal import Intrinsics
        from vslam_replay.estimator_params import load_localslam_params, mono_cam_fields

        intr = None
        if cfg.calibration_source(load_localslam_params(cfg.localslam_params)) == "camera_info":
            for sel in cfg.streams.values():
                if sel.role == "monocular_camera":
                    sc = (package.calibration.get("sensors") or {}).get(cam_id or "")
                    if sc:
                        intr = intrinsics_from_v1_camera(sc)
                    break
        overrides = None
        extrinsics = cfg.v1_extrinsics
        from vslam_replay.synthetic_xy import native_inputs, synthetic_xy_enabled

        if synthetic_xy_enabled(cfg.raw):

            try:
                *_, extrinsics = native_inputs(package, cfg)
            except DatasetV1Error as exc:
                result.collector.add(Finding(Severity.FATAL, "SYNTHETIC_INIT_XY", str(exc)))
                result.success = False
                return result
            overrides = {
                "Initialization_mode": cfg.raw["estimator"]["initialization_mode"],
                "Publish_visual_tracks": True,
            }
        out_y = output_dir / "effective_localslam_params.yaml"
        write_effective_localslam_yaml(
            cfg.localslam_params,
            out_y,
            intr,
            None,
            extrinsics,
            cfg.localslam_params_overlay,
            overrides,
        )
        result.effective_localslam_yaml = str(out_y)
        result.calibration_summary["v1_physical_extrinsics"] = cfg.v1_extrinsics
        result.calibration_summary["yaml_mono_cam_after"] = mono_cam_fields(
            load_localslam_params(out_y)
        )
    elif cfg.v1_extrinsics:
        result.calibration_summary.setdefault("v1_physical_extrinsics", cfg.v1_extrinsics)
    result.calibration_summary.update(cal_sum)
    if cfg.native_v1:
        clock_rel = (package.manifest.get("clock") or {}).get("bag_storage", {}).get(
            "relation_to_acquisition"
        )
        if clock_rel == "transport_delay":
            to_remove = [
                f
                for f in result.collector.findings
                if f.code == "CLOCK_DOMAIN"
            ]
            for f in to_remove:
                result.collector.findings.remove(f)
    result.success = not result.collector.has_fatal
    return result


def validate_contract_only(
    package: NativeDatasetPackage,
    *,
    localslam_params: Path,
    output_dir: Optional[Path] = None,
) -> "ValidationResult":
    from vslam_replay.validator import ValidationResult, validate_dataset

    coll = FindingCollector()
    manifest_preflight(package, coll)
    streams = streams_for_contract_validation(package)
    v1_ext = None
    for s in (package.calibration.get("sensors") or {}).values():
        if isinstance(s, dict) and "fx" in s and "T_parent_child" in s:
            try:
                v1_ext = extrinsics_from_v1_camera(s)
                break
            except (KeyError, ValueError):
                pass
    cfg = ReplayConfig(
        contract_version=DATASET_SCHEMA,
        bag_uri=str(package.bag_path),
        dataset_profile="contract_v1",
        localslam_params=localslam_params,
        globalslam_params=None,
        enable_globalslam=False,
        calibration_manifest=None,
        camera_info_image_path="raw",
        calibration_source_override="camera_info",
        altitude_input_mode_override="derived_altitude",
        streams=streams,
        cameras={},
        raw={},
        native_v1=True,
        dataset_package_root=package.root,
        v1_manifest=package.manifest,
        v1_calibration_path=package.root / str(package.manifest.get("calibration")),
        v1_events_path=(
            (package.root / str(package.manifest["events"])).resolve()
            if package.manifest.get("events")
            else None
        ),
        v1_extrinsics=v1_ext,
    )
    if coll.has_fatal:
        return ValidationResult(
            False, str(package.bag_path), "contract_v1", coll
        )
    return validate_native_dataset(package, cfg, output_dir=output_dir)