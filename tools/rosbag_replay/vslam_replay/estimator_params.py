"""Read production estimator YAML parameters (read-only)."""
from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import yaml


_NESTED_NODE_KEYS = (
    "/lslam",
    "lslam",
    "/webotbridge",
    "/control",
    "/plot2",
    "/gslam",
    "/EKFslam",
)


def unwrap_estimator_parameters(params: Dict[str, Any]) -> Dict[str, Any]:
    """Flatten combined bringup YAML nested under another node's ros__parameters.

    Canonical quad profiles store LocalSLAM keys under ``/lslam``. Wrapping the
    whole document as ``/EKFslam/ros__parameters`` leaves Range_* and Visual_*
    nested so standalone launch never loads them.
    """
    if not isinstance(params, dict):
        return {}
    inner: Optional[Dict[str, Any]] = None
    for key in ("/lslam", "lslam"):
        block = params.get(key)
        if isinstance(block, dict) and isinstance(block.get("ros__parameters"), dict):
            inner = dict(block["ros__parameters"])
            break
    if inner is None:
        return dict(params)
    for k, v in params.items():
        if k in _NESTED_NODE_KEYS:
            continue
        if isinstance(v, dict) and "ros__parameters" in v:
            continue
        inner[k] = v
    return inner


def _extract_ros_parameters(doc: Dict[str, Any]) -> Dict[str, Any]:
    if not isinstance(doc, dict):
        return {}
    for key in ("/**", "/lslam", "/EKFslam", "/gslam"):
        if key in doc and isinstance(doc[key], dict):
            rp = doc[key].get("ros__parameters")
            if isinstance(rp, dict):
                return unwrap_estimator_parameters(dict(rp))
    if "ros__parameters" in doc:
        return unwrap_estimator_parameters(dict(doc["ros__parameters"]))
    return unwrap_estimator_parameters(dict(doc))


def load_localslam_params(path: Path) -> Dict[str, Any]:
    with open(path, encoding="utf-8") as f:
        doc = yaml.safe_load(f)
    return _extract_ros_parameters(doc)


def load_globalslam_params(path: Path) -> Dict[str, Any]:
    with open(path, encoding="utf-8") as f:
        doc = yaml.safe_load(f)
    return _extract_ros_parameters(doc)


def mono_cam_fields(params: Dict[str, Any]) -> Dict[str, Any]:
    keys = [
        "Mono_cam_img_rows",
        "Mono_cam_img_cols",
        "Mono_cam_fc_u",
        "Mono_cam_fc_v",
        "Mono_cam_cc_u",
        "Mono_cam_cc_v",
        "Mono_cam_alpha_c",
        "Mono_cam_distortions",
        "Mono_cam_frame_period",
    ]
    return {k: params.get(k) for k in keys if k in params}


def compare_mono_cam(
    lslam: Dict[str, Any], gslam: Dict[str, Any], tol: float = 1e-6
) -> List[str]:
    mismatches: List[str] = []
    for k in (
        "Mono_cam_img_rows",
        "Mono_cam_img_cols",
        "Mono_cam_fc_u",
        "Mono_cam_fc_v",
        "Mono_cam_cc_u",
        "Mono_cam_cc_v",
        "Mono_cam_alpha_c",
    ):
        a, b = lslam.get(k), gslam.get(k)
        if a is None or b is None:
            mismatches.append(f"{k} missing in one YAML")
            continue
        if isinstance(a, (int, float)) and isinstance(b, (int, float)):
            if abs(float(a) - float(b)) > tol:
                mismatches.append(f"{k}: LocalSLAM={a} GlobalSLAM={b}")
        elif a != b:
            mismatches.append(f"{k}: LocalSLAM={a} GlobalSLAM={b}")
    d_a = lslam.get("Mono_cam_distortions") or []
    d_b = gslam.get("Mono_cam_distortions") or []
    if len(d_a) < 2 or len(d_b) < 2:
        mismatches.append("Mono_cam_distortions incomplete")
    else:
        for i in range(min(5, max(len(d_a), len(d_b)))):
            va = float(d_a[i]) if i < len(d_a) else 0.0
            vb = float(d_b[i]) if i < len(d_b) else 0.0
            if abs(va - vb) > tol:
                mismatches.append(f"Mono_cam_distortions[{i}]: {va} vs {vb}")
    return mismatches


def profile_stream_requirements(
    profile: str,
    altitude_mode: str,
    speed_update: bool,
    cal_source: str,
) -> Tuple[List[str], List[str]]:
    """Returns (required_roles, optional_roles)."""
    from vslam_replay.contract import PROFILE_REQUIRED_STREAMS

    req = list(PROFILE_REQUIRED_STREAMS.get(profile, []))
    if profile == "localslam_with_velocity" or speed_update:
        if "body_velocity" not in req:
            req.append("body_velocity")
    if altitude_mode == "derived_altitude":
        req.append("altitude_relative")
    elif altitude_mode == "fluid_pressure":
        req.append("fluid_pressure")
    else:
        req.append("altitude_relative")
    opt: List[str] = []
    if cal_source == "camera_info":
        req.append("camera_calibration")
    return req, opt