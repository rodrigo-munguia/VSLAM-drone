"""Generate effective estimator YAML (never overwrite sources)."""
from __future__ import annotations

from copy import deepcopy
from pathlib import Path
from typing import Any, Dict, Optional

import yaml

from vslam_replay.camera_cal import Intrinsics
from vslam_replay.estimator_params import load_localslam_params, unwrap_estimator_parameters


def _wrap_localslam_params(params: Dict[str, Any]) -> Dict[str, Any]:
    return {"/EKFslam": {"ros__parameters": params}}


def apply_intrinsics_to_params(params: Dict[str, Any], intr: Intrinsics) -> Dict[str, Any]:
    out = deepcopy(params)
    out["Mono_cam_img_rows"] = intr.height
    out["Mono_cam_img_cols"] = intr.width
    out["Mono_cam_fc_u"] = float(intr.fc_u)
    out["Mono_cam_fc_v"] = float(intr.fc_v)
    out["Mono_cam_cc_u"] = float(intr.cc_u)
    out["Mono_cam_cc_v"] = float(intr.cc_v)
    out["Mono_cam_alpha_c"] = float(intr.alpha_c)
    d = list(intr.distortions)
    while len(d) < 5:
        d.append(0.0)
    out["Mono_cam_distortions"] = d[:5]
    return out


def apply_frame_period(params: Dict[str, Any], period_s: float) -> Dict[str, Any]:
    out = deepcopy(params)
    out["Mono_cam_frame_period"] = float(period_s)
    return out


def apply_localslam_overlay(
    params: Dict[str, Any], overlay_path: Optional[Path]
) -> Dict[str, Any]:
    if overlay_path is None:
        return params
    overlay = unwrap_estimator_parameters(load_localslam_params(overlay_path))
    out = deepcopy(params)
    out.update(overlay)
    return out


def write_effective_localslam_yaml(
    base_path: Path,
    out_path: Path,
    intr: Optional[Intrinsics],
    mono_cam_frame_period: Optional[float],
    extrinsics: Optional[Dict[str, float]] = None,
    overlay_path: Optional[Path] = None,
    parameter_overrides: Optional[Dict[str, Any]] = None,
) -> Path:
    params = unwrap_estimator_parameters(load_localslam_params(base_path))
    params = apply_localslam_overlay(params, overlay_path)

    if intr is not None:
        params = apply_intrinsics_to_params(params, intr)
    if mono_cam_frame_period is not None:
        params = apply_frame_period(params, mono_cam_frame_period)
    if extrinsics:
        for k, v in extrinsics.items():
            params[k] = v

    if parameter_overrides:
        params.update(parameter_overrides)
    out_doc = _wrap_localslam_params(params)

    out_path.parent.mkdir(parents=True, exist_ok=True)
    with open(out_path, "w", encoding="utf-8") as f:
        yaml.safe_dump(out_doc, f, default_flow_style=False, sort_keys=False)
    return out_path


def write_effective_globalslam_yaml(
    base_path: Path,
    out_path: Path,
    intr: Optional[Intrinsics],
    mono_cam_frame_period: Optional[float],
    extrinsics: Optional[Dict[str, float]] = None,
) -> Path:
    with open(base_path, encoding="utf-8") as f:
        doc = yaml.safe_load(f)
    wrapper = None
    if "/gslam" in doc:
        params = doc["/gslam"]["ros__parameters"]
        wrapper = "/gslam"
    elif "/**" in doc:
        params = doc["/**"]["ros__parameters"]
        wrapper = "/**"
    else:
        params = _extract_flat(doc)
        wrapper = None

    if intr is not None:
        params = apply_intrinsics_to_params(params, intr)
    if mono_cam_frame_period is not None:
        params = apply_frame_period(params, mono_cam_frame_period)
    if extrinsics:
        for k, v in extrinsics.items():
            params[k] = v

    if wrapper == "/gslam":
        out_doc = {"/gslam": {"ros__parameters": params}}
    elif wrapper == "/**":
        out_doc = {"/**": {"ros__parameters": params}}
    else:
        out_doc = {"/gslam": {"ros__parameters": params}}

    out_path.parent.mkdir(parents=True, exist_ok=True)
    with open(out_path, "w", encoding="utf-8") as f:
        yaml.safe_dump(out_doc, f, default_flow_style=False, sort_keys=False)
    return out_path


def _extract_flat(doc: Dict[str, Any]) -> Dict[str, Any]:
    if "ros__parameters" in doc:
        return dict(doc["ros__parameters"])
    return dict(doc)