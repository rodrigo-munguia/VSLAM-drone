"""Ground-truth → LocalSLAM public odom reference transform (native replay).

Matches webotbridge ``gt_frame_conversions.hpp`` / EstimatorReference policy:
  p_E = R_z(-yaw_enu) * (p_G - p_ref) + robot_init_public

``yaw_enu`` is ``EstimatorReference.yaw_enu_equivalent`` (= -yaw_at_home_internal).
``p_G`` is truth_enu position; ``p_ref`` is GT position at ``heading_stamp``.
"""
from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field
from typing import Any, Optional

import numpy as np

D_AXIS = (1.0, -1.0, -1.0)
DEFAULT_MAX_DT_S = 0.15


def wrap_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def yaw_from_quat(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def stamp_msg_to_sec(stamp: dict) -> float:
    return float(stamp["sec"]) + 1e-9 * float(stamp["nanosec"])


def internal_robot_init_to_public(xi: float, yi: float, zi: float) -> tuple[float, float, float]:
    return D_AXIS[0] * xi, D_AXIS[1] * yi, D_AXIS[2] * zi


def rotate_world_to_heading(
    dx_w: float, dy_w: float, dz_w: float, yaw_enu: float
) -> tuple[float, float, float]:
    """Same as webotbridge::gt::rotate_world_to_heading (R_z(-yaw_enu) on horizontal)."""
    c = math.cos(yaw_enu)
    s = math.sin(yaw_enu)
    hx = c * dx_w + s * dy_w
    hy = -s * dx_w + c * dy_w
    return hx, hy, dz_w


def truth_enu_position_to_public_odom(
    x_g: float,
    y_g: float,
    z_g: float,
    *,
    yaw_enu: float,
    origin_x: float,
    origin_y: float,
    origin_z: float,
    robot_init_internal: tuple[float, float, float],
) -> tuple[float, float, float]:
    hx, hy, hz = rotate_world_to_heading(
        x_g - origin_x, y_g - origin_y, z_g - origin_z, yaw_enu
    )
    ox, oy, oz = internal_robot_init_to_public(*robot_init_internal)
    return hx + ox, hy + oy, hz + oz


def truth_enu_position_to_public_odom_inverse(
    x_e: float,
    y_e: float,
    z_e: float,
    *,
    yaw_enu: float,
    origin_x: float,
    origin_y: float,
    origin_z: float,
    robot_init_internal: tuple[float, float, float],
) -> tuple[float, float, float]:
    ox, oy, oz = internal_robot_init_to_public(*robot_init_internal)
    hx, hy, hz = x_e - ox, y_e - oy, z_e - oz
    c = math.cos(yaw_enu)
    s = math.sin(yaw_enu)
    dx_w = c * hx - s * hy
    dy_w = s * hx + c * hy
    return dx_w + origin_x, dy_w + origin_y, hz + origin_z


def interpolate_xyz_at_t(
    traj: np.ndarray, t_query: float, max_dt: float
) -> tuple[Optional[np.ndarray], float, str]:
    """traj columns: t, x, y, z, ..."""
    if len(traj) == 0:
        return None, float("nan"), "empty trajectory"
    ts = traj[:, 0]
    if t_query < ts[0]:
        dt = ts[0] - t_query
        if dt > max_dt:
            return None, dt, "query before history"
        return traj[0, 1:4], dt, ""
    if t_query > ts[-1]:
        dt = t_query - ts[-1]
        if dt > max_dt:
            return None, dt, "query after history"
        return traj[-1, 1:4], dt, ""
    j = int(np.searchsorted(ts, t_query))
    if j == 0:
        return traj[0, 1:4], abs(ts[0] - t_query), ""
    a, b = traj[j - 1], traj[j]
    span = b[0] - a[0]
    u = (t_query - a[0]) / span if span > 1e-12 else 0.0
    pos = a[1:4] + u * (b[1:4] - a[1:4])
    dt = min(abs(t_query - a[0]), abs(b[0] - t_query))
    return pos, float(dt), ""


@dataclass
class GtReferenceTransform:
    """Fixed session reference: truth_enu → public odom (E)."""

    valid: bool = False
    method: str = ""
    source_frame: str = "truth_enu"
    destination_frame: str = "odom"
    session_epoch_id: int = 0
    reference_t_acq_s: float = 0.0
    heading_stamp_acq_s: float = 0.0
    gt_assoc_t_acq_s: float = 0.0
    gt_assoc_dt_s: float = 0.0
    est_ref_t_acq_s: float = 0.0
    yaw_enu: float = 0.0
    delta_yaw_paired: float = 0.0
    origin_x: float = 0.0
    origin_y: float = 0.0
    origin_z: float = 0.0
    robot_init_internal: tuple[float, float, float] = (0.0, 0.0, 0.0)
    robot_init_public: tuple[float, float, float] = (0.0, 0.0, 0.0)
    est_ref_position: tuple[float, float, float] = (0.0, 0.0, 0.0)
    failure_reason: str = ""
    notes: list[str] = field(default_factory=list)

    def to_json(self) -> dict[str, Any]:
        d = asdict(self)
        d["robot_init_internal"] = list(self.robot_init_internal)
        d["robot_init_public"] = list(self.robot_init_public)
        d["est_ref_position"] = list(self.est_ref_position)
        return d

    @classmethod
    def from_json(cls, data: dict[str, Any]) -> "GtReferenceTransform":
        ref = cls()
        for k, v in data.items():
            if k in ("robot_init_internal", "robot_init_public", "est_ref_position"):
                setattr(ref, k, tuple(v))
            elif hasattr(ref, k):
                setattr(ref, k, v)
        return ref

    def transform_position(self, x_g: float, y_g: float, z_g: float) -> tuple[float, float, float]:
        if not self.valid:
            raise RuntimeError(self.failure_reason or "reference invalid")
        return truth_enu_position_to_public_odom(
            x_g,
            y_g,
            z_g,
            yaw_enu=self.yaw_enu,
            origin_x=self.origin_x,
            origin_y=self.origin_y,
            origin_z=self.origin_z,
            robot_init_internal=self.robot_init_internal,
        )


def resolve_from_estimator_reference(
    ref_msg: dict[str, Any],
    gt_traj: np.ndarray,
    est_traj: np.ndarray,
    *,
    max_dt: float = DEFAULT_MAX_DT_S,
    gt_source_frame: str = "truth_enu",
    dest_frame: str = "odom",
) -> GtReferenceTransform:
    out = GtReferenceTransform(
        source_frame=gt_source_frame,
        destination_frame=dest_frame,
        method="estimator_reference_webots",
    )
    if not ref_msg.get("valid"):
        out.failure_reason = "EstimatorReference valid=false"
        return out
    if not ref_msg.get("heading_valid"):
        out.failure_reason = "EstimatorReference heading_valid=false"
        return out

    heading_stamp = ref_msg.get("heading_stamp") or {}
    t_heading = stamp_msg_to_sec(heading_stamp)
    out.heading_stamp_acq_s = t_heading
    out.reference_t_acq_s = t_heading
    out.session_epoch_id = int(ref_msg.get("epoch_id") or 0)
    out.yaw_enu = float(ref_msg.get("yaw_enu_equivalent") or 0.0)

    pos_h, dt_h, reason = interpolate_xyz_at_t(gt_traj, t_heading, max_dt)
    if pos_h is None:
        out.failure_reason = f"GT at heading_stamp: {reason}"
        return out
    out.gt_assoc_t_acq_s = t_heading
    out.gt_assoc_dt_s = dt_h
    out.origin_x, out.origin_y, out.origin_z = float(pos_h[0]), float(pos_h[1]), float(pos_h[2])

    if ref_msg.get("altitude_update_enabled") and ref_msg.get("altitude_valid"):
        t_alt = stamp_msg_to_sec(ref_msg["altitude_stamp"])
        pos_a, dt_a, reason_a = interpolate_xyz_at_t(gt_traj, t_alt, max_dt)
        if pos_a is None:
            out.failure_reason = f"GT at altitude_stamp: {reason_a}"
            return out
        out.origin_z = float(pos_a[2])

    ri = (
        float(ref_msg.get("robot_init_x") or 0.0),
        float(ref_msg.get("robot_init_y") or 0.0),
        float(ref_msg.get("robot_init_z") or 0.0),
    )
    out.robot_init_internal = ri
    out.robot_init_public = internal_robot_init_to_public(*ri)

    pos_e, dt_e, reason_e = interpolate_xyz_at_t(est_traj, t_heading, max_dt)
    if pos_e is not None:
        out.est_ref_t_acq_s = t_heading
        out.est_ref_position = (float(pos_e[0]), float(pos_e[1]), float(pos_e[2]))
    else:
        out.notes.append(f"est odom at heading_stamp: {reason_e}")

    out.valid = True
    out.failure_reason = ""
    return out


def resolve_paired_odom_fallback(
    gt_traj: np.ndarray,
    est_traj: np.ndarray,
    *,
    t_ref: Optional[float] = None,
    max_dt: float = DEFAULT_MAX_DT_S,
    gt_source_frame: str = "truth_enu",
    dest_frame: str = "odom",
) -> GtReferenceTransform:
    """Fallback when EstimatorReference was not recorded: first est sample + yaw delta."""
    out = GtReferenceTransform(
        source_frame=gt_source_frame,
        destination_frame=dest_frame,
        method="paired_odom_yaw_fallback",
    )
    if len(est_traj) == 0 or len(gt_traj) == 0:
        out.failure_reason = "empty est or gt trajectory"
        return out
    t_ref = float(t_ref if t_ref is not None else est_traj[0, 0])
    out.reference_t_acq_s = t_ref
    out.heading_stamp_acq_s = t_ref

    idx_e = int(np.argmin(np.abs(est_traj[:, 0] - t_ref)))
    pe = est_traj[idx_e]
    out.est_ref_t_acq_s = float(pe[0])
    out.est_ref_position = (float(pe[1]), float(pe[2]), float(pe[3]))

    pg, dt_g, reason_g = interpolate_xyz_at_t(gt_traj, float(pe[0]), max_dt)
    if pg is None:
        out.failure_reason = f"GT at first odom: {reason_g}"
        return out
    out.gt_assoc_t_acq_s = float(pe[0])
    out.gt_assoc_dt_s = dt_g
    out.origin_x, out.origin_y, out.origin_z = float(pg[0]), float(pg[1]), float(pg[2])

    if est_traj.shape[1] >= 8 and gt_traj.shape[1] >= 8:
        qe = pe[4:8]
        yaw_e = yaw_from_quat(qe[0], qe[1], qe[2], qe[3])
        idx_g = int(np.argmin(np.abs(gt_traj[:, 0] - pe[0])))
        qg = gt_traj[idx_g, 4:8]
        yaw_g = yaw_from_quat(qg[0], qg[1], qg[2], qg[3])
        out.delta_yaw_paired = wrap_angle(yaw_e - yaw_g)
        out.yaw_enu = -out.delta_yaw_paired
        out.notes.append(
            "paired_odom_yaw_fallback: yaw_enu=-(yaw_est-yaw_gt) at first odom; "
            "uses message quaternions (cross-frame). Prefer EstimatorReference or "
            "offline_estimator_reference.json from init attitude."
        )
    else:
        out.failure_reason = "trajectory missing quaternion columns"
        return out

    out.robot_init_internal = (0.0, 0.0, 0.0)
    out.robot_init_public = (0.0, 0.0, 0.0)
    out.valid = True
    return out


def resolve_reference_for_session(
    gt_traj: np.ndarray,
    est_traj: np.ndarray,
    estimator_refs: list[dict[str, Any]],
    *,
    offline_ref: Optional[dict[str, Any]] = None,
    max_dt: float = DEFAULT_MAX_DT_S,
) -> GtReferenceTransform:
    valid_refs = [r for r in estimator_refs if r.get("valid")]
    if valid_refs:
        ref = valid_refs[-1]
        resolved = resolve_from_estimator_reference(
            ref, gt_traj, est_traj, max_dt=max_dt
        )
        if resolved.valid:
            return resolved
    if offline_ref and offline_ref.get("valid"):
        resolved = resolve_from_estimator_reference(
            offline_ref, gt_traj, est_traj, max_dt=max_dt
        )
        if resolved.valid:
            resolved.method = str(
                offline_ref.get("method") or "offline_estimator_reference"
            )
            return resolved
    return resolve_paired_odom_fallback(gt_traj, est_traj, max_dt=max_dt)


def transform_gt_trajectory(
    gt_traj: np.ndarray, ref: GtReferenceTransform
) -> np.ndarray:
    if not ref.valid:
        return np.zeros((0, 8))
    out_rows = []
    for row in gt_traj:
        x, y, z = ref.transform_position(float(row[1]), float(row[2]), float(row[3]))
        if gt_traj.shape[1] >= 8:
            out_rows.append([row[0], x, y, z, row[4], row[5], row[6], row[7]])
        else:
            out_rows.append([row[0], x, y, z])
    return np.asarray(out_rows, dtype=np.float64)


def yaw_xy_align_diagnostic(
    est: np.ndarray, gt: np.ndarray
) -> tuple[np.ndarray, dict[str, float]]:
    """Full-window SE(2) diagnostic (not physical reference)."""
    if len(est) < 2:
        return est.copy(), {"yaw": 0.0, "tx": 0.0, "ty": 0.0, "det": 1.0}
    e, g = est[:, :2], gt[:, :2]
    mu_e, mu_g = e.mean(0), g.mean(0)
    U, _, Vt = np.linalg.svd((e - mu_e).T @ (g - mu_g))
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt = Vt.copy()
        Vt[-1, :] *= -1
        R = Vt.T @ U.T
    t = mu_g - R @ mu_e
    out = est.copy()
    out[:, :2] = (R @ e.T).T + t
    yaw = float(math.atan2(R[1, 0], R[0, 0]))
    return out, {"yaw": yaw, "tx": float(t[0]), "ty": float(t[1]), "det": float(np.linalg.det(R))}


def load_odom_csv_extended(path) -> np.ndarray:
    from pathlib import Path

    p = Path(path)
    if not p.exists():
        return np.zeros((0, 8))
    import csv

    rows = []
    with p.open(encoding="utf-8") as f:
        r = csv.DictReader(f)
        fields = r.fieldnames or []
        has_q = all(k in fields for k in ("qx", "qy", "qz", "qw"))
        for row in r:
            base = [float(row["t"]), float(row["x"]), float(row["y"]), float(row["z"])]
            if has_q:
                base.extend(
                    [
                        float(row["qx"]),
                        float(row["qy"]),
                        float(row["qz"]),
                        float(row["qw"]),
                    ]
                )
            rows.append(base)
    if not rows:
        return np.zeros((0, 8))
    arr = np.asarray(rows, dtype=np.float64)
    if arr.shape[1] == 4:
        pad = np.zeros((len(arr), 4))
        pad[:, 3] = 1.0
        arr = np.hstack([arr, pad])
    return arr


def save_reference_json(path, refs: list[GtReferenceTransform]) -> None:
    from pathlib import Path

    Path(path).write_text(
        json.dumps({"references": [r.to_json() for r in refs]}, indent=2),
        encoding="utf-8",
    )


def load_offline_estimator_reference(path) -> Optional[dict[str, Any]]:
    """Optional replay artifact when EstimatorReference was not recorded (offline reconstruction)."""
    from pathlib import Path

    p = Path(path)
    if not p.exists():
        return None
    data = json.loads(p.read_text(encoding="utf-8"))
    if isinstance(data, dict) and data.get("valid") is not None:
        return data
    return data.get("estimator_reference") or data.get("reference")


def load_estimator_reference_messages(path) -> list[dict[str, Any]]:
    from pathlib import Path

    p = Path(path)
    if not p.exists():
        return []
    data = json.loads(p.read_text(encoding="utf-8"))
    if isinstance(data, list):
        return data
    return list(data.get("messages") or data.get("references") or [])