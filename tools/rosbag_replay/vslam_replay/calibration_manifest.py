"""Dataset-associated calibration manifest (extrinsics + intrinsics record)."""
from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import yaml


MANIFEST_CONTRACT = "vslam-calibration-manifest/1.0.0"


def load_manifest(path: Path) -> Dict[str, Any]:
    with open(path, encoding="utf-8") as f:
        data = yaml.safe_load(f)
    if not isinstance(data, dict):
        raise ValueError("calibration manifest must be a YAML mapping")
    return data


def extract_extrinsics(manifest: Dict[str, Any]) -> Optional[Dict[str, float]]:
    ext = manifest.get("extrinsics") or manifest.get("Mono_cam_2_robot")
    if not isinstance(ext, dict):
        return None
    keys = [
        "Mono_cam_2_robot_axis_x",
        "Mono_cam_2_robot_axis_y",
        "Mono_cam_2_robot_axis_z",
        "Mono_cam_2_robot_pos_x",
        "Mono_cam_2_robot_pos_y",
        "Mono_cam_2_robot_pos_z",
    ]
    out: Dict[str, float] = {}
    for k in keys:
        if k in ext:
            out[k] = float(ext[k])
        elif k.replace("Mono_cam_2_robot_", "") in ext:
            short = k.replace("Mono_cam_2_robot_", "")
            out[k] = float(ext[short])
    return out if len(out) == len(keys) else None


def validate_manifest_for_replay(
    manifest: Optional[Dict[str, Any]], extrinsics_required: bool
) -> Tuple[bool, str]:
    if not extrinsics_required:
        return True, ""
    if manifest is None:
        return False, "extrinsics required but no calibration_manifest provided"
    ext = extract_extrinsics(manifest)
    if ext is None:
        return False, "calibration_manifest missing complete Mono_cam_2_robot_* extrinsics"
    return True, ""


def manifest_required_streams(manifest: Dict[str, Any]) -> List[str]:
    streams = manifest.get("streams") or {}
    topics: List[str] = []
    for key in ("image_topic", "camera_info_topic"):
        if streams.get(key):
            topics.append(str(streams[key]))
    return topics


def validate_manifest_structure(manifest: Dict[str, Any]) -> List[str]:
    issues: List[str] = []
    if manifest.get("contract_version") != MANIFEST_CONTRACT:
        issues.append(
            f"contract_version must be {MANIFEST_CONTRACT} "
            f"(got {manifest.get('contract_version')!r})"
        )
    streams = manifest.get("streams")
    if not isinstance(streams, dict):
        issues.append("streams mapping required")
    else:
        for key in ("image_topic", "camera_info_topic"):
            if not streams.get(key):
                issues.append(f"streams.{key} required")
    conv = manifest.get("conventions") or {}
    if not conv.get("body_frame") or not conv.get("camera_frame"):
        issues.append("conventions.body_frame and conventions.camera_frame required")
    if not manifest.get("provenance"):
        issues.append("provenance description required")
    ext = extract_extrinsics(manifest)
    if ext is None:
        issues.append("extrinsics Mono_cam_2_robot_* incomplete")
    return issues