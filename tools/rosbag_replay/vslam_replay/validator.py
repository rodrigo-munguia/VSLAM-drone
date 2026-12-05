"""Full-streaming dataset validation."""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Set, Tuple

from rosidl_runtime_py.utilities import get_message
from rclpy.serialization import deserialize_message

from vslam_replay.bag_io import (
    BagMetadata,
    load_bag_metadata,
    open_sequential_reader,
    stamp_to_ns,
    stamp_valid,
)
from vslam_replay.camera_cal import Intrinsics, intrinsics_equal
from vslam_replay.config_loader import ReplayConfig, StreamSelection
from vslam_replay.diagnostics import Finding, FindingCollector, Severity

V1_REORDER_WARN_NS = int(50e6)
from vslam_replay.effective_yaml import write_effective_localslam_yaml
from vslam_replay.estimator_params import (
    compare_mono_cam,
    load_globalslam_params,
    load_localslam_params,
    mono_cam_fields,
    profile_stream_requirements,
)
from vslam_replay.frequency import StreamTimingStats
from vslam_replay import message_checks
from vslam_replay.calibration_manifest import (
    extract_extrinsics,
    load_manifest,
    manifest_required_streams,
    validate_manifest_for_replay,
    validate_manifest_structure,
)
from vslam_replay.extrinsic_conversion import params_match_tf_manifest
from vslam_replay.effective_yaml import write_effective_globalslam_yaml
from vslam_replay.tf_static import analyze_tf_static_for_camera, parse_tf_message

# Cross-stream coverage gap if no message for this duration (nanoseconds)
COVERAGE_GAP_WARN_NS = int(0.5 * 1e9)
SIG_GAP_NS = int(0.2 * 1e9)
# Consecutive message: Δrecord_time vs Δheader.stamp (playback pacing vs acquisition)
DELTA_TIMING_WARN_NS = int(50e6)  # 50 ms
DELTA_TIMING_FATAL_NS = int(1e9)  # 1 s
ABS_EPOCH_ACQ_NS = int(1e15)  # acq stamps below this treated as relative/sim epoch
ABS_EPOCH_RECORD_NS = int(1e15)


@dataclass
class ValidationResult:
    success: bool
    bag_uri: str
    profile: str
    collector: FindingCollector
    timing: Dict[str, StreamTimingStats] = field(default_factory=dict)
    calibration_summary: Dict[str, Any] = field(default_factory=dict)
    initialization: Dict[str, Any] = field(default_factory=dict)
    clock_summary: Dict[str, Any] = field(default_factory=dict)
    tf_static_summary: Dict[str, Any] = field(default_factory=dict)
    image_encoding: Optional[str] = None
    effective_localslam_yaml: Optional[str] = None
    internal_error: Optional[str] = None

    def to_dict(self) -> Dict[str, Any]:
        self.collector.flush_aggregates()
        return {
            "success": self.success,
            "bag_uri": self.bag_uri,
            "dataset_profile": self.profile,
            "findings": [f.to_dict() for f in self.collector.findings],
            "fatal_count": len(self.collector.by_severity(Severity.FATAL)),
            "warning_count": len(self.collector.by_severity(Severity.WARNING)),
            "timing": {k: v.to_dict() for k, v in self.timing.items()},
            "calibration_summary": self.calibration_summary,
            "initialization": self.initialization,
            "clock_summary": self.clock_summary,
            "tf_static_summary": self.tf_static_summary,
            "image_encoding": self.image_encoding,
            "effective_localslam_yaml": self.effective_localslam_yaml,
            "internal_error": self.internal_error,
        }


def _metadata_preflight(
    meta: BagMetadata,
    cfg: ReplayConfig,
    lslam: Dict[str, Any],
    coll: FindingCollector,
) -> Dict[str, StreamSelection]:
    """Fast metadata checks; returns active topic->stream map."""
    topic_index = meta.topic_map()
    alt_mode = cfg.altitude_input_mode_resolved(lslam)
    speed = bool(lslam.get("Speed_update", False))
    cal_src = cfg.calibration_source(lslam)
    if cfg.dataset_profile == "contract_v1":
        required_roles, _ = [], []
    else:
        required_roles, _ = profile_stream_requirements(
            cfg.dataset_profile, alt_mode, speed, cal_src
        )
    if cfg.enable_globalslam or cfg.dataset_profile == "localslam_globalslam":
        cfg.enable_globalslam = True

    # Exclusive altitude
    has_alt = "altitude_relative" in cfg.streams
    has_pres = "fluid_pressure" in cfg.streams
    if has_alt and has_pres and cfg.dataset_profile != "contract_v1":
        coll.add(
            Finding(
                Severity.FATAL,
                "ALT_EXCLUSIVE",
                "Cannot select both altitude_relative and fluid_pressure streams",
            )
        )

    active: Dict[str, StreamSelection] = {}
    for role, sel in cfg.streams.items():
        if not sel.bag_topic:
            continue
        if role == "body_velocity" and not speed and role not in required_roles:
            continue
        if role in ("ground_truth_odom", "ground_truth_point"):
            if not sel.required:
                continue
        active[sel.bag_topic] = sel

        if sel.bag_topic not in topic_index:
            if role in required_roles or sel.required:
                coll.add(
                    Finding(
                        Severity.FATAL,
                        "TOPIC_MISSING",
                        f"Required topic not in bag: {sel.bag_topic}",
                        topic=sel.bag_topic,
                        hint="Fix bag_topic in replay configuration",
                    )
                )
            continue
        actual_type = topic_index[sel.bag_topic].message_type
        if actual_type != sel.message_type:
            coll.add(
                Finding(
                    Severity.FATAL,
                    "TYPE_MISMATCH",
                    f"Topic {sel.bag_topic} type {actual_type} != "
                    f"expected {sel.message_type}",
                    topic=sel.bag_topic,
                )
            )

    for role in required_roles:
        if role not in cfg.streams:
            coll.add(
                Finding(
                    Severity.FATAL,
                    "STREAM_NOT_CONFIGURED",
                    f"Profile requires stream role '{role}' in configuration",
                )
            )
            continue
        sel = cfg.streams[role]
        if role == "camera_calibration" and cal_src != "camera_info":
            continue
        if not sel.bag_topic or sel.bag_topic not in topic_index:
            if role in required_roles:
                coll.add(
                    Finding(
                        Severity.FATAL,
                        "MANDATORY_STREAM",
                        f"Mandatory stream '{role}' not mapped to bag topic",
                    )
                )

    return active


def validate_dataset(
    bag_uri: str | Path,
    cfg: ReplayConfig,
    output_dir: Optional[Path] = None,
) -> ValidationResult:
    coll = FindingCollector()
    bag_path = str(Path(bag_uri).resolve())
    try:
        meta = load_bag_metadata(bag_uri)
    except Exception as e:
        coll.add(Finding(Severity.FATAL, "BAG_METADATA", str(e)))
        return ValidationResult(
            success=False,
            bag_uri=bag_path,
            profile=cfg.dataset_profile,
            collector=coll,
            internal_error=str(e),
        )

    try:
        lslam = load_localslam_params(cfg.localslam_params)
    except Exception as e:
        coll.add(Finding(Severity.FATAL, "ESTIMATOR_YAML", str(e)))
        return ValidationResult(False, bag_path, cfg.dataset_profile, coll)

    gslam_params = None
    if cfg.enable_globalslam or cfg.dataset_profile == "localslam_globalslam":
        if not cfg.globalslam_params:
            coll.add(
                Finding(
                    Severity.FATAL,
                    "GS_CONFIG",
                    "GlobalSLAM profile requires estimator.globalslam_params",
                )
            )
        else:
            try:
                gslam_params = load_globalslam_params(cfg.globalslam_params)
                for m in compare_mono_cam(lslam, gslam_params):
                    coll.add(Finding(Severity.FATAL, "GS_CALIB_MISMATCH", m))
            except Exception as e:
                coll.add(Finding(Severity.FATAL, "GS_YAML", str(e)))

    active = _metadata_preflight(meta, cfg, lslam, coll)
    if coll.has_fatal:
        return ValidationResult(False, bag_path, cfg.dataset_profile, coll)

    selected_topics: Set[str] = set(active.keys())
    role_by_topic = {sel.bag_topic: sel.role for sel in active.values()}

    timing: Dict[str, StreamTimingStats] = {
        t: StreamTimingStats(topic=t) for t in selected_topics
    }

    type_cache: Dict[str, Any] = {}
    image_wh: Optional[Tuple[int, int]] = None
    image_wh_by_topic: Dict[str, Tuple[int, int]] = {}
    caminfo_pair_topic: Dict[str, str] = {}
    if cfg.native_v1 and cfg.v1_manifest:
        sensors = cfg.v1_manifest.get("sensors") or []
        id_to_topic = {
            str(s.get("id")): str(s.get("topic"))
            for s in sensors
            if s.get("id") and s.get("topic")
        }
        for s in sensors:
            if s.get("role") != "camera_info":
                continue
            pair_id = s.get("pair")
            if pair_id and str(pair_id) in id_to_topic:
                caminfo_pair_topic[str(s["topic"])] = id_to_topic[str(pair_id)]
    image_encoding: Optional[str] = None
    cal_intrinsics: Optional[Intrinsics] = None
    cal_wh: Optional[Tuple[int, int]] = None
    cal_src = cfg.calibration_source(lslam)
    image_path = cfg.camera_info_image_path

    valid_attitude_count = 0
    first_attitude_ns: Optional[int] = None
    first_image_ns: Optional[int] = None
    first_alt_ns: Optional[int] = None
    first_range_ns: Optional[int] = None

    acq_min: Optional[int] = None
    acq_max: Optional[int] = None
    record_min: Optional[int] = None
    record_max: Optional[int] = None
    clock_topic_present = any(t.name == "/clock" for t in meta.topics)

    assoc_min = float(lslam.get("Range_assoc_min_m", 0.4))
    assoc_max = float(lslam.get("Range_assoc_max_m", 6.0))
    range_assoc_violations = 0

    expected_meta_msgs = sum(
        meta.topic_map()[t].message_count
        for t in selected_topics
        if t in meta.topic_map()
    )

    try:
        reader = open_sequential_reader(meta)
    except Exception as e:
        coll.add(Finding(Severity.FATAL, "BAG_OPEN", str(e)))
        return ValidationResult(False, bag_path, cfg.dataset_profile, coll, internal_error=str(e))

    processed_selected = 0
    topic_indices: Dict[str, int] = {}
    tf_edges = []
    tf_msg_type = None
    scan_tf = "/tf_static" in meta.topic_map()

    while reader.has_next():
        topic, data, record_time = reader.read_next()
        if scan_tf and topic == "/tf_static":
            if tf_msg_type is None:
                tf_msg_type = get_message("tf2_msgs/msg/TFMessage")
            tf_edges.extend(parse_tf_message(deserialize_message(data, tf_msg_type)))
            continue
        if topic not in selected_topics:
            continue
        processed_selected += 1
        idx = topic_indices.get(topic, 0)
        topic_indices[topic] = idx + 1
        role = role_by_topic[topic]

        msg_type = active[topic].message_type
        if msg_type not in type_cache:
            type_cache[msg_type] = get_message(msg_type)
        msg = deserialize_message(data, type_cache[msg_type])

        stats = timing[topic]
        acq_ns: Optional[int] = None
        err: Optional[str] = None

        if role == "monocular_camera":
            acq_ns, err = message_checks.check_image(msg)
            if err is None and acq_ns is not None:
                if image_encoding is None:
                    image_encoding = str(msg.encoding)
                wh = (msg.width, msg.height)
                image_wh_by_topic[topic] = wh
                if image_wh is None:
                    image_wh = wh
                elif image_wh != wh and cfg.dataset_profile != "contract_v1":
                    coll.add(
                        Finding(
                            Severity.FATAL,
                            "IMAGE_SIZE_DRIFT",
                            f"Image size changed from {image_wh} to {wh}",
                            topic=topic,
                            message_index=idx,
                            stamp_ns=acq_ns,
                        )
                    )
                if first_image_ns is None:
                    first_image_ns = acq_ns

        elif role == "imu_attitude":
            acq_ns, err, ok = message_checks.check_imu_attitude(msg)
            if ok:
                valid_attitude_count += 1
                if first_attitude_ns is None and acq_ns is not None:
                    first_attitude_ns = acq_ns

        elif role == "altitude_relative":
            acq_ns, err = message_checks.check_altitude(msg)
            if err is None and first_alt_ns is None and acq_ns is not None:
                first_alt_ns = acq_ns

        elif role == "fluid_pressure":
            if not stamp_valid(msg.header.stamp):
                acq_ns, err = None, "invalid header.stamp"
            else:
                acq_ns = stamp_to_ns(msg.header.stamp)
                if not math.isfinite(msg.fluid_pressure):
                    err = "fluid_pressure non-finite"
                elif first_alt_ns is None:
                    first_alt_ns = acq_ns

        elif role == "downward_range":
            v1_min, v1_max = cfg.v1_range_limits or (assoc_min, assoc_max)
            check_min, check_max = (
                (v1_min, v1_max) if cfg.native_v1 and cfg.v1_range_limits else (assoc_min, assoc_max)
            )
            acq_ns, err, warn = message_checks.check_range(msg, check_min, check_max)
            if warn and cfg.native_v1 and cfg.v1_range_limits:
                if msg.range < assoc_min or msg.range > assoc_max:
                    range_assoc_violations += 1
            elif warn:
                range_assoc_violations += 1
            if err is None and first_range_ns is None and acq_ns is not None:
                first_range_ns = acq_ns

        elif role == "body_velocity":
            acq_ns, err = message_checks.check_body_velocity(msg)

        elif role == "camera_calibration":
            acq_ns, err, intr = message_checks.check_camera_info(msg, image_path)
            if err is None and intr is not None:
                if cal_wh is None:
                    cal_wh = (intr.width, intr.height)
                if cal_intrinsics is None:
                    cal_intrinsics = intr
                elif not intrinsics_equal(cal_intrinsics, intr):
                    coll.add(
                        Finding(
                            Severity.WARNING,
                            "CAL_DRIFT",
                            "CameraInfo intrinsics changed during bag",
                            topic=topic,
                            message_index=idx,
                            stamp_ns=acq_ns,
                        )
                    )
                if topic in caminfo_pair_topic:
                    ref_wh = image_wh_by_topic.get(caminfo_pair_topic[topic])
                else:
                    ref_wh = image_wh
                if ref_wh is not None and (intr.width, intr.height) != ref_wh:
                    coll.add(
                        Finding(
                            Severity.FATAL,
                            "CAL_IMAGE_SIZE",
                            f"CameraInfo {intr.width}x{intr.height} != "
                            f"image {ref_wh[0]}x{ref_wh[1]}",
                            topic=topic,
                            message_index=idx,
                        )
                    )
        else:
            if hasattr(msg, "header") and stamp_valid(msg.header.stamp):
                acq_ns = stamp_to_ns(msg.header.stamp)

        if err:
            coll.add(
                Finding(
                    Severity.FATAL,
                    "MSG_INVALID",
                    err,
                    topic=topic,
                    message_index=idx,
                    stamp_ns=acq_ns,
                )
            )

        stats.observe(acq_ns, record_time)
        if stats._prev_stamp_ns and acq_ns is not None:
            stats.note_gap(acq_ns - stats._prev_stamp_ns, SIG_GAP_NS)

        if acq_ns is not None:
            acq_min = acq_ns if acq_min is None else min(acq_min, acq_ns)
            acq_max = acq_ns if acq_max is None else max(acq_max, acq_ns)
        record_min = record_time if record_min is None else min(record_min, record_time)
        record_max = record_time if record_max is None else max(record_max, record_time)

    # Message count vs metadata
    for t, sel in active.items():
        if t not in meta.topic_map():
            continue
        expected = meta.topic_map()[t].message_count
        actual = timing[t].count
        if actual != expected:
            coll.add(
                Finding(
                    Severity.FATAL,
                    "MSG_COUNT",
                    f"Scanned {actual} messages, metadata says {expected}",
                    topic=t,
                )
            )

    if range_assoc_violations > 0:
        sev = Severity.WARNING
        code = "RANGE_ASSOC_GATE"
        if cfg.native_v1 and cfg.v1_range_limits:
            sev = Severity.PROFILE_INCOMPATIBLE
            code = "PROFILE_RANGE_GATE"
        coll.add(
            Finding(
                sev,
                code,
                f"{range_assoc_violations} range samples outside "
                f"({assoc_min}, {assoc_max}) m LocalSLAM association gates "
                f"(dataset ROS validity uses {cfg.v1_range_limits}); "
                f"altitude fallback may apply if Range_allow_altitude_fallback",
            )
        )

    coll.flush_aggregates()

    for t, stats in timing.items():
        if stats.backward_count > 0 and not cfg.native_v1:
            coll.add(
                Finding(
                    Severity.FATAL,
                    "STAMP_BACKWARD",
                    f"{stats.backward_count} backward acquisition timestamps in bag scan order",
                    topic=t,
                    hint="Use explicit dataset preparation to reorder by acquisition time; "
                    "estimator rejects late_measurement for stale arrivals",
                )
            )
        if stats.invalid_stamp_count > 0:
            coll.add(
                Finding(
                    Severity.FATAL,
                    "STAMP_INVALID",
                    f"{stats.invalid_stamp_count} invalid acquisition stamps",
                    topic=t,
                )
            )
        if stats.duplicate_count > 0:
            coll.add(
                Finding(
                    Severity.WARNING,
                    "STAMP_DUPLICATE",
                    f"{stats.duplicate_count} duplicate acquisition timestamps",
                    topic=t,
                )
            )

    # Timing stats vs estimator params
    cam_stats = None
    for t, sel in active.items():
        if sel.role == "monocular_camera":
            cam_stats = timing[t]
            break
    mono_period_yaml = float(lslam.get("Mono_cam_frame_period", 0.033333))
    derived_period = None
    period_rel_err: Optional[float] = None
    median_interval_ns = (
        cam_stats.approximate_median_interval_ns() if cam_stats else None
    )
    if cam_stats and cam_stats.mean_interval_ns():
        derived_period = cam_stats.mean_interval_ns() / 1e9
        period_rel_err = abs(derived_period - mono_period_yaml) / mono_period_yaml
        if period_rel_err > 0.15:
            coll.add(
                Finding(
                    Severity.WARNING,
                    "CAM_PERIOD",
                    f"Mean camera interval {derived_period:.4f}s differs from "
                    f"Mono_cam_frame_period {mono_period_yaml}s by {period_rel_err*100:.1f}%",
                    hint="Consider effective YAML with derived Mono_cam_frame_period",
                )
            )

    att_interval_yaml = float(lslam.get("Attitude_meas_min_interval_ms", 20.0))
    for t, sel in active.items():
        if sel.role == "imu_attitude" and timing[t].mean_interval_ns():
            mean_ms = timing[t].mean_interval_ns() / 1e6
            if mean_ms < att_interval_yaml * 0.5:
                coll.add(
                    Finding(
                        Severity.INFO,
                        "ATT_RATE",
                        f"IMU attitude mean interval {mean_ms:.2f}ms "
                        f"< Attitude_meas_min_interval_ms={att_interval_yaml}",
                    )
                )

    per_stream_clock: Dict[str, Any] = {}
    for t, stats in timing.items():
        td = stats.to_dict()
        per_stream_clock[t] = {
            k: td[k]
            for k in td
            if k.startswith("record_offset") or k.startswith("delta_timing")
        }
        mism = td.get("delta_timing_mismatch_count", 0)
        max_err = td.get("max_delta_timing_error_ns", 0) or 0
        if max_err > DELTA_TIMING_FATAL_NS:
            sev = (
                Severity.WARNING
                if cfg.native_v1
                else Severity.FATAL
            )
            coll.add(
                Finding(
                    sev,
                    "CLOCK_DELTA_MISMATCH",
                    f"Δrecord vs Δacquisition exceeded 1s (max {max_err/1e6:.1f}ms) on {t}",
                    topic=t,
                    hint=(
                        "Native v1: transport_delay between bag timeline and header.stamp "
                        if cfg.native_v1
                        else None
                    ),
                )
            )
        elif mism > 0 and max_err > DELTA_TIMING_WARN_NS:
            coll.add(
                Finding(
                    Severity.WARNING,
                    "CLOCK_DELTA_JITTER",
                    f"{mism} interval pairs differ by >5ms (max {max_err/1e6:.1f}ms) on {t}",
                    topic=t,
                )
            )

    acq_epoch_relative = acq_max is not None and acq_max < ABS_EPOCH_ACQ_NS
    record_epoch_absolute = record_min is not None and record_min > ABS_EPOCH_RECORD_NS
    record_near_acq = (
        record_min is not None
        and acq_min is not None
        and abs(record_min - acq_min) < int(10e9)
        and record_max is not None
        and acq_max is not None
        and abs((record_max - record_min) - (acq_max - acq_min)) < int(5e9)
    )
    if (
        acq_epoch_relative
        and record_epoch_absolute
        and not (cfg.dataset_prepared or record_near_acq or cfg.native_v1)
    ):
        coll.add(
            Finding(
                Severity.FATAL,
                "CLOCK_DOMAIN",
                "header.stamp appears sim-relative while bag record times use "
                "absolute epoch; ros2 bag play --clock will not align with "
                "message acquisition stamps without recording-side remapping",
                hint="Re-record with header.stamp in the same domain as /clock, "
                "or remap stamps during acquisition",
            )
        )

    clock_summary: Dict[str, Any] = {
        "bag_start_time_ns": meta.starting_time_ns,
        "acquisition_span_ns": (acq_max - acq_min) if acq_min and acq_max else None,
        "record_time_span_ns": (record_max - record_min)
        if record_min is not None
        else None,
        "clock_topic_in_bag": clock_topic_present,
        "per_stream_record_offsets": per_stream_clock,
        "playback_note": (
            "ros2 bag play --clock advances ROS time from bag record timeline; "
            "estimator uses message header.stamp for acquisition"
        ),
    }
    clock_summary["acquisition_epoch_relative"] = acq_epoch_relative
    clock_summary["record_epoch_absolute"] = record_epoch_absolute
    if acq_min is not None and acq_max is not None:
        clock_summary["acquisition_first_ns"] = acq_min
        clock_summary["acquisition_last_ns"] = acq_max
    if record_min is not None and record_max is not None:
        clock_summary["record_first_ns"] = record_min
        clock_summary["record_last_ns"] = record_max

    if (
        image_wh
        and cal_wh
        and image_wh != cal_wh
        and cfg.dataset_profile != "contract_v1"
        and len(image_wh_by_topic) <= 1
    ):
        coll.add(
            Finding(
                Severity.FATAL,
                "CAL_IMAGE_SIZE",
                f"CameraInfo {cal_wh[0]}x{cal_wh[1]} != image {image_wh[0]}x{image_wh[1]}",
            )
        )

    tf_summary: Dict[str, Any] = {}
    optical_frame = cal_intrinsics.optical_frame if cal_intrinsics else ""
    if tf_edges:
        tf_summary = analyze_tf_static_for_camera(tf_edges, optical_frame).to_dict()
        if tf_summary.get("ambiguous"):
            coll.add(
                Finding(
                    Severity.WARNING,
                    "TF_EXTRINSIC_AMBIGUOUS",
                    "; ".join(tf_summary.get("notes", [])) or "tf_static ambiguous",
                )
            )

    manifest_data = None
    manifest_ext = None
    manifest_version = None
    has_camera = any(sel.role == "monocular_camera" for sel in active.values())
    extrinsics_required = (
        has_camera
        and cal_src == "camera_info"
        and not (cfg.native_v1 and cfg.v1_extrinsics)
    )
    if cfg.calibration_manifest:
        try:
            manifest_data = load_manifest(cfg.calibration_manifest)
            manifest_ext = extract_extrinsics(manifest_data)
            manifest_version = manifest_data.get("contract_version")
            for issue in validate_manifest_structure(manifest_data):
                coll.add(Finding(Severity.FATAL, "EXTRINSIC_MANIFEST", issue))
            for mtopic in manifest_required_streams(manifest_data):
                if mtopic not in {sel.bag_topic for sel in active.values()}:
                    coll.add(
                        Finding(
                            Severity.FATAL,
                            "EXTRINSIC_MANIFEST",
                            f"manifest stream topic {mtopic} does not match replay config",
                        )
                    )
        except Exception as e:
            coll.add(Finding(Severity.FATAL, "MANIFEST", str(e)))

    ok_man, man_err = validate_manifest_for_replay(manifest_data, extrinsics_required)
    if not ok_man:
        coll.add(
            Finding(
                Severity.FATAL,
                "EXTRINSIC_MISSING",
                man_err,
                hint="Provide calibration_manifest with verified Mono_cam_2_robot_*; "
                "do not use Webots quad YAML extrinsics blindly",
            )
        )
    elif manifest_ext and tf_edges:
        for edge in tf_summary.get("edges", []):
            if (
                edge.get("child") == optical_frame
                or edge.get("child") in (optical_frame, "camera_optical")
            ):
                t = edge.get("translation", [0, 0, 0])
                q = edge.get("rotation_xyzw", [0, 0, 0, 1])
                for issue in params_match_tf_manifest(
                    manifest_ext,
                    (float(t[0]), float(t[1]), float(t[2])),
                    (float(q[0]), float(q[1]), float(q[2]), float(q[3])),
                ):
                    coll.add(
                        Finding(
                            Severity.FATAL,
                            "EXTRINSIC_TF_MISMATCH",
                            issue,
                        )
                    )
                break

    # Calibration resolution
    cal_summary: Dict[str, Any] = {
        "calibration_source": cal_src,
        "camera_info_image_path": image_path,
        "image_resolution": list(image_wh) if image_wh else None,
        "image_encoding": image_encoding,
        "manifest_version": manifest_version,
        "manifest_extrinsics": manifest_ext,
        "tf_static": tf_summary,
    }
    if cal_src == "yaml":
        cal_summary["yaml_mono_cam"] = mono_cam_fields(lslam)
        if cal_intrinsics is not None:
            coll.add(
                Finding(
                    Severity.INFO,
                    "CAL_UNUSED_BAG",
                    "Bag contains CameraInfo but Calibration_source=yaml uses estimator YAML",
                )
            )
    elif cal_src == "camera_info":
        if cal_intrinsics is None:
            coll.add(
                Finding(
                    Severity.FATAL,
                    "CAL_MISSING",
                    "Calibration_source=camera_info but no valid CameraInfo in stream",
                )
            )
        else:
            cal_summary["resolved_intrinsics"] = {
                "width": cal_intrinsics.width,
                "height": cal_intrinsics.height,
                "fc_u": cal_intrinsics.fc_u,
                "fc_v": cal_intrinsics.fc_v,
                "distortions_k1_k2": cal_intrinsics.distortions[:2],
            }

    if cal_src == "yaml" and image_wh:
        rows = int(lslam.get("Mono_cam_img_rows", 0))
        cols = int(lslam.get("Mono_cam_img_cols", 0))
        if (cols, rows) != image_wh:
            coll.add(
                Finding(
                    Severity.FATAL,
                    "YAML_IMAGE_SIZE",
                    f"YAML Mono_cam_img_cols/rows {cols}x{rows} != image {image_wh[0]}x{image_wh[1]}",
                    hint="Use camera_info calibration or update YAML via manifest (not Webots defaults)",
                )
            )

    # Initialization window
    init_info: Dict[str, Any] = {
        "valid_attitude_messages": valid_attitude_count,
        "first_attitude_stamp_ns": first_attitude_ns,
        "first_image_stamp_ns": first_image_ns,
        "first_altitude_stamp_ns": first_alt_ns,
        "first_range_stamp_ns": first_range_ns,
    }
    if valid_attitude_count == 0:
        coll.add(
            Finding(
                Severity.FATAL,
                "INIT_ATTITUDE",
                "No valid attitude orientation messages in selected IMU stream",
                hint="Raw gyro/accel alone is insufficient; need AHRS orientation on Imu",
            )
        )
    init_start = first_attitude_ns
    if init_start is not None:
        if first_alt_ns is not None and first_alt_ns > init_start + int(5e9):
            coll.add(
                Finding(
                    Severity.WARNING,
                    "INIT_ALT_LATE",
                    "Altitude measurements start >5s after first valid attitude",
                )
            )
        if first_image_ns is not None and first_image_ns > init_start + int(10e9):
            coll.add(
                Finding(
                    Severity.WARNING,
                    "INIT_IMAGE_LATE",
                    "Camera frames start >10s after first valid attitude",
                )
            )
    init_info["earliest_plausible_init_ns"] = init_start

    # Cross-stream temporal overlap (warn)
    streams_ns = [
        ("attitude", first_attitude_ns),
        ("image", first_image_ns),
        ("altitude", first_alt_ns),
        ("range", first_range_ns),
    ]
    present = [(n, t) for n, t in streams_ns if t is not None]
    if len(present) >= 2:
        latest_first = max(t for _, t in present)
        earliest_first = min(t for _, t in present)
        if latest_first - earliest_first > COVERAGE_GAP_WARN_NS:
            coll.add(
                Finding(
                    Severity.WARNING,
                    "INIT_OVERLAP",
                    "First messages of required streams differ by "
                    f"{(latest_first-earliest_first)/1e9:.2f}s",
                )
            )

    effective_path: Optional[str] = None
    if output_dir and not coll.has_fatal:
        output_dir.mkdir(parents=True, exist_ok=True)
        intr_for_yaml = cal_intrinsics if cal_src == "camera_info" else None
        period_override = None
        if (
            period_rel_err is not None
            and period_rel_err > 0.15
            and median_interval_ns is not None
        ):
            period_override = median_interval_ns / 1e9
        out_y = output_dir / "effective_localslam_params.yaml"
        extr = cfg.v1_extrinsics if cfg.v1_extrinsics else manifest_ext
        write_effective_localslam_yaml(
            cfg.localslam_params,
            out_y,
            intr_for_yaml,
            period_override,
            extr,
            cfg.localslam_params_overlay,
        )
        effective_path = str(out_y)
        if cfg.globalslam_params:
            gs_out = output_dir / "effective_globalslam_params.yaml"
            write_effective_globalslam_yaml(
                cfg.globalslam_params,
                gs_out,
                intr_for_yaml,
                period_override,
                manifest_ext,
            )
            for mm in compare_mono_cam(
                load_localslam_params(out_y),
                load_globalslam_params(gs_out),
            ):
                coll.add(Finding(Severity.FATAL, "GS_CAL_MISMATCH", mm))

    success = not coll.has_fatal
    return ValidationResult(
        success=success,
        bag_uri=bag_path,
        profile=cfg.dataset_profile,
        collector=coll,
        timing=timing,
        calibration_summary=cal_summary,
        initialization=init_info,
        clock_summary=clock_summary,
        tf_static_summary=tf_summary,
        image_encoding=image_encoding,
        effective_localslam_yaml=effective_path,
    )

