"""Load and validate replay operator YAML."""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional

import yaml

from vslam_replay.contract import CONTRACT_VERSION, STREAM_TYPES
from vslam_replay.paths import resolve_config_path


@dataclass
class StreamSelection:
    role: str
    bag_topic: str
    message_type: str
    required: bool = True
    remaps_to: Optional[str] = None

    @classmethod
    def from_dict(cls, role: str, data: Dict[str, Any]) -> "StreamSelection":
        if not data.get("bag_topic"):
            raise ValueError(f"streams.{role}: bag_topic is required")
        msg_type = data.get("message_type") or STREAM_TYPES.get(role)
        if not msg_type:
            raise ValueError(f"streams.{role}: message_type required")
        return cls(
            role=role,
            bag_topic=str(data["bag_topic"]),
            message_type=str(msg_type),
            required=bool(data.get("required", True)),
            remaps_to=data.get("remaps_to"),
        )


@dataclass
class ReplayConfig:
    contract_version: str
    bag_uri: Optional[str]
    dataset_profile: str
    localslam_params: Path
    localslam_params_overlay: Optional[Path]
    globalslam_params: Optional[Path]
    enable_globalslam: bool
    calibration_manifest: Optional[Path]
    camera_info_image_path: str
    calibration_source_override: Optional[str]
    altitude_input_mode_override: Optional[str]
    streams: Dict[str, StreamSelection] = field(default_factory=dict)
    cameras: Dict[str, Dict[str, str]] = field(default_factory=dict)
    raw: Dict[str, Any] = field(default_factory=dict)
    topics_config_path: Optional[Path] = None
    dataset_prepared: bool = False
    native_v1: bool = False
    dataset_package_root: Optional[Path] = None
    v1_manifest: Optional[Dict[str, Any]] = None
    v1_calibration_path: Optional[Path] = None
    v1_events_path: Optional[Path] = None
    v1_extrinsics: Optional[Dict[str, float]] = None
    v1_range_limits: Optional[tuple[float, float]] = None

    def altitude_mode(self, estimator_params: Dict[str, Any]) -> str:
        return str(estimator_params.get("Altitude_input_mode", "derived_altitude"))

    def calibration_source(self, estimator_params: Dict[str, Any]) -> str:
        if self.calibration_source_override:
            return self.calibration_source_override
        return str(estimator_params.get("Calibration_source", "yaml"))

    def altitude_input_mode_resolved(self, estimator_params: Dict[str, Any]) -> str:
        if self.altitude_input_mode_override:
            return self.altitude_input_mode_override
        return self.altitude_mode(estimator_params)


def _load_yaml(path: Path) -> Dict[str, Any]:
    with open(path, encoding="utf-8") as f:
        data = yaml.safe_load(f)
    if not isinstance(data, dict):
        raise ValueError(f"YAML root must be a mapping: {path}")
    return data


def _merge_topics_file(main: Dict[str, Any], config_dir: Path) -> Dict[str, Any]:
    topics_path = main.get("topics_config")
    if not topics_path:
        return main
    tp = resolve_config_path(str(topics_path), config_dir)
    topics_data = _load_yaml(tp)
    merged = dict(main)
    for key in ("streams", "cameras", "playback_allowlist", "contract_version"):
        if key in topics_data and key not in merged:
            merged[key] = topics_data[key]
    if "streams" in topics_data:
        merged["streams"] = topics_data["streams"]
    if "cameras" in topics_data:
        merged["cameras"] = topics_data["cameras"]
    merged["_topics_config_path"] = str(tp)
    return merged


def load_replay_config(config_path: Path, bag_override: Optional[str] = None) -> ReplayConfig:
    config_dir = config_path.parent
    data = _load_yaml(config_path)
    data = _merge_topics_file(data, config_dir)

    replay = data.get("replay", {})
    estimator = data.get("estimator", {})
    profiles = data.get("profiles", {})
    launch = estimator.get("launch", {})

    contract_version = str(
        data.get("contract_version")
        or replay.get("contract_version")
        or CONTRACT_VERSION
    )

    bag_uri = bag_override or replay.get("bag_uri")
    profile = str(profiles.get("dataset_profile", "localslam_no_velocity"))

    lslam_rel = estimator.get("localslam_params")
    if not lslam_rel:
        raise ValueError("estimator.localslam_params is required")
    lslam_path = resolve_config_path(str(lslam_rel), config_dir)

    overlay_path = None
    overlay_rel = estimator.get("localslam_params_overlay")
    if overlay_rel:
        overlay_path = resolve_config_path(str(overlay_rel), config_dir)

    gs_path = None
    gs_rel = estimator.get("globalslam_params")
    if gs_rel:
        gs_path = resolve_config_path(str(gs_rel), config_dir)

    cal_manifest = None
    if data.get("calibration_manifest"):
        cal_manifest = resolve_config_path(str(data["calibration_manifest"]), config_dir)

    cam_path = str(
        data.get("camera_info_image_path")
        or estimator.get("camera_info_image_path")
        or "raw"
    )
    cal_override = estimator.get("calibration_source")
    alt_override = estimator.get("altitude_input_mode")
    if cam_path not in ("raw", "rectified"):
        raise ValueError("camera_info_image_path must be raw or rectified")

    streams_raw = data.get("streams", {})
    native_block = data.get("native_dataset") or {}
    if not streams_raw and not native_block.get("sensor_ids"):
        raise ValueError(
            "streams section is required (or native_dataset.sensor_ids for v1 packages)"
        )
    streams = {
        role: StreamSelection.from_dict(role, spec)
        for role, spec in streams_raw.items()
    }

    dataset_block = data.get("dataset") or {}
    prepared_flag = bool(dataset_block.get("prepared", False))

    return ReplayConfig(
        contract_version=contract_version,
        bag_uri=str(bag_uri) if bag_uri else None,
        dataset_profile=profile,
        localslam_params=lslam_path,
        localslam_params_overlay=overlay_path,
        globalslam_params=gs_path,
        enable_globalslam=bool(launch.get("enable_globalslam", False)),
        calibration_manifest=cal_manifest,
        dataset_prepared=prepared_flag,
        camera_info_image_path=cam_path,
        calibration_source_override=str(cal_override) if cal_override else None,
        altitude_input_mode_override=str(alt_override) if alt_override else None,
        streams=streams,
        cameras=dict(data.get("cameras", {})),
        raw=data,
        topics_config_path=Path(data["_topics_config_path"])
        if data.get("_topics_config_path")
        else None,
    )