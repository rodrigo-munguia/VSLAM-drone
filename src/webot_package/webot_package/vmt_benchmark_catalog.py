"""Authoritative VMT benchmark marker catalog helpers (visualization only)."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import numpy as np

from webot_package import multirotor_site

# Original A8a1–A8b2 six-marker identities (poses must remain unchanged).
ORIGINAL_IDS = (7, 12, 18, 23, 31, 42)
# A8b3 expanded catalog (original six + six new).
EXPECTED_IDS = (3, 7, 9, 12, 15, 18, 23, 25, 31, 35, 42, 47)


def resolve_markers_gt_path(world_key: str = "vmt_benchmark/vmt_oval.wbt") -> Path:
    path, _ = multirotor_site.resolve_site(world_key)
    catalog = path.parent / "markers_gt.json"
    if not catalog.is_file():
        raise FileNotFoundError(f"markers_gt.json missing beside {path}")
    return catalog.resolve()


def load_catalog(path: Path | None = None) -> dict[str, Any]:
    catalog_path = path or resolve_markers_gt_path()
    data = json.loads(catalog_path.read_text())
    if int(data.get("schema_version", -1)) != 1:
        raise ValueError(f"unsupported markers_gt schema_version in {catalog_path}")
    return data


def require_side_length(catalog: dict[str, Any], configured_m: float, *, tol: float = 1e-9) -> float:
    L = float(catalog["side_length_m"])
    if abs(L - float(configured_m)) > tol:
        raise ValueError(
            f"marker side length mismatch: catalog L={L} m vs configured {configured_m} m")
    for marker in catalog["markers"]:
        if abs(float(marker["side_length_m"]) - L) > tol:
            raise ValueError(
                f"per-marker L mismatch for id={marker['id']}: "
                f"{marker['side_length_m']} vs catalog {L}")
    return L


def marker_records(catalog: dict[str, Any]) -> list[dict[str, Any]]:
    markers = list(catalog["markers"])
    ids = [int(m["id"]) for m in markers]
    if len(ids) != len(set(ids)):
        raise ValueError(f"duplicate marker IDs in catalog: {ids}")
    if sorted(ids) != sorted(EXPECTED_IDS):
        raise ValueError(f"unexpected marker IDs {ids}; expected {list(EXPECTED_IDS)}")
    # Preserve catalog file order for publishers; callers may sort as needed.
    return markers


def catalog_ids(catalog: dict[str, Any] | None = None) -> list[int]:
    data = catalog if catalog is not None else load_catalog()
    return [int(m["id"]) for m in marker_records(data)]


def parse_marker_id(raw: str) -> int | None:
    """Parse VMT detection id strings such as ``aruco_4x4_50/7`` or plain ``7``."""
    raw = (raw or "").strip()
    if not raw:
        return None
    if "/" in raw:
        raw = raw.rsplit("/", 1)[-1].strip()
    try:
        return int(raw)
    except ValueError:
        pass
    parts = raw.replace("-", "_").split("_")
    for token in reversed(parts):
        try:
            return int(token)
        except ValueError:
            continue
    return None


def quat_wxyz_to_xyzw(q: list[float]) -> list[float]:
    w, x, y, z = (float(v) for v in q)
    return [x, y, z, w]


def rotation_matrix(marker: dict[str, Any]) -> np.ndarray:
    return np.array(marker["rotation_matrix_row_major"], float).reshape(3, 3)


def physical_orientation_error_rad(q_est_xyzw: np.ndarray, q_gt_wxyz: np.ndarray) -> float:
    """Geodesic angle with quaternion sign invariance: 2 acos(|qᵀ q|)."""
    qe = np.asarray(q_est_xyzw, float)
    # Convert est xyzw → wxyz for dot with catalog wxyz
    qe_wxyz = np.array([qe[3], qe[0], qe[1], qe[2]], float)
    qg = np.asarray(q_gt_wxyz, float)
    qe_wxyz = qe_wxyz / np.linalg.norm(qe_wxyz)
    qg = qg / np.linalg.norm(qg)
    c = float(np.clip(abs(np.dot(qe_wxyz, qg)), 0.0, 1.0))
    return 2.0 * math.acos(c)


def square_corners_enu(marker: dict[str, Any], side_length_m: float) -> np.ndarray:
    """Outer black-boundary corners P0..P3 in ENU (closed strip needs P0 again)."""
    L = float(side_length_m)
    obj = np.array([
        [-L / 2, +L / 2, 0.0],
        [+L / 2, +L / 2, 0.0],
        [+L / 2, -L / 2, 0.0],
        [-L / 2, -L / 2, 0.0],
    ])
    R = rotation_matrix(marker)
    p = np.array(marker["position_enu_m"], float)
    return p + (R @ obj.T).T
