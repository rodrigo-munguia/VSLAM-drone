"""Post-replay trajectory metrics with GT reference alignment."""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np

from vslam_replay.gt_reference_transform import (
    DEFAULT_MAX_DT_S,
    GtReferenceTransform,
    load_estimator_reference_messages,
    load_offline_estimator_reference,
    load_odom_csv_extended,
    resolve_reference_for_session,
    transform_gt_trajectory,
    yaw_xy_align_diagnostic,
)


def associate_timed(
    est: np.ndarray, gt: np.ndarray, max_dt: float = DEFAULT_MAX_DT_S
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    if len(est) == 0 or len(gt) == 0:
        return np.zeros((0, 4)), np.zeros((0, 4)), np.zeros(0)
    gt_t = gt[:, 0]
    e_rows, g_rows, dts = [], [], []
    for row in est:
        j = int(np.searchsorted(gt_t, row[0]))
        cands = [c for c in (j - 1, j) if 0 <= c < len(gt)]
        best, best_dt = None, max_dt
        for k in cands:
            dt = abs(gt_t[k] - row[0])
            if dt <= best_dt:
                best_dt, best = dt, k
        if best is not None:
            e_rows.append(row)
            g_rows.append(gt[best])
            dts.append(best_dt)
    return (
        np.asarray(e_rows),
        np.asarray(g_rows),
        np.asarray(dts, dtype=np.float64),
    )


def ate_metrics(est_xyz: np.ndarray, gt_xyz: np.ndarray) -> dict:
    if len(est_xyz) == 0:
        return {
            "n_pairs": 0,
            "ate_rmse_xyz": None,
            "ate_rmse_xy": None,
            "ate_rmse_z": None,
            "final_err_xy": None,
            "final_err_xyz": None,
        }
    d = est_xyz - gt_xyz
    nrm = np.linalg.norm(d, axis=1)
    nrm_xy = np.linalg.norm(d[:, :2], axis=1)
    nrm_z = np.abs(d[:, 2])
    return {
        "n_pairs": int(len(est_xyz)),
        "ate_rmse_xyz": float(np.sqrt((nrm**2).mean())),
        "ate_rmse_xy": float(np.sqrt((nrm_xy**2).mean())),
        "ate_rmse_z": float(np.sqrt((nrm_z**2).mean())),
        "final_err_xy": float(nrm_xy[-1]),
        "final_err_xyz": float(nrm[-1]),
        "mean_err_xy": float(nrm_xy.mean()),
    }


def path_length(xyz: np.ndarray) -> float:
    if len(xyz) < 2:
        return 0.0
    return float(np.linalg.norm(np.diff(xyz[:, 1:4], axis=0), axis=1).sum())


def _filter_window(arr: np.ndarray, t0: float, t1: float) -> np.ndarray:
    if len(arr) == 0:
        return arr
    mask = (arr[:, 0] >= t0) & (arr[:, 0] <= t1)
    return arr[mask]


def _read_eval_window(output_dir: Path) -> dict | None:
    path = output_dir / "trajectories" / "evaluation_window.json"
    if not path.exists():
        return None
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return None


def _write_aligned_csv(path: Path, traj: np.ndarray) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["t", "x", "y", "z", "qx", "qy", "qz", "qw"])
        for row in traj:
            if traj.shape[1] >= 8:
                w.writerow([*row[:8]])
            else:
                w.writerow([row[0], row[1], row[2], row[3], 0, 0, 0, 1])


def analyze(output_dir: Path) -> dict:
    traj_dir = output_dir / "trajectories"
    est_full = load_odom_csv_extended(traj_dir / "localslam_odom.csv")
    gt_full = load_odom_csv_extended(traj_dir / "ground_truth_odom.csv")
    ref_msgs = load_estimator_reference_messages(traj_dir / "estimator_reference_messages.json")
    offline_ref = load_offline_estimator_reference(
        traj_dir / "offline_estimator_reference.json"
    )

    est_dur = float(est_full[-1, 0] - est_full[0, 0]) if len(est_full) > 1 else 0.0
    gt_dur = float(gt_full[-1, 0] - gt_full[0, 0]) if len(gt_full) > 1 else 0.0
    overlap = 0.0
    if len(est_full) > 0 and len(gt_full) > 0:
        lo = max(float(est_full[0, 0]), float(gt_full[0, 0]))
        hi = min(float(est_full[-1, 0]), float(gt_full[-1, 0]))
        overlap = max(0.0, hi - lo)

    eval_win = _read_eval_window(output_dir)
    est_eval = est_full
    gt_eval = gt_full
    eval_policy = {"mode": "full_recording"}
    if eval_win and eval_win.get("start_acq_s") is not None:
        t0 = float(eval_win["start_acq_s"])
        t1 = float(eval_win["stop_acq_s"])
        est_eval = _filter_window(est_full, t0, t1)
        gt_eval = _filter_window(gt_full, t0, t1)
        eval_policy = {
            "mode": "recorded_slam_window",
            "start_acq_s": t0,
            "stop_acq_s": t1,
        }

    session_ref = resolve_reference_for_session(
        gt_full, est_full, ref_msgs, offline_ref=offline_ref
    )

    ref_path = traj_dir / "ground_truth_reference.json"
    ref_path.write_text(
        json.dumps({"session_reference": session_ref.to_json()}, indent=2),
        encoding="utf-8",
    )

    raw_e, raw_g, assoc_dt = associate_timed(est_eval, gt_eval)
    raw_metrics = ate_metrics(raw_e[:, 1:4], raw_g[:, 1:4])
    raw_metrics["alignment"] = "raw_cross_frame_diagnostic_only"
    raw_metrics["assoc_dt_mean_s"] = (
        float(assoc_dt.mean()) if len(assoc_dt) else None
    )
    raw_metrics["assoc_dt_max_s"] = float(assoc_dt.max()) if len(assoc_dt) else None

    physical_metrics = None
    if session_ref.valid:
        aligned_gt_full = transform_gt_trajectory(gt_full, session_ref)
        _write_aligned_csv(traj_dir / "ground_truth_aligned_odom.csv", aligned_gt_full)
        if eval_win and eval_win.get("start_acq_s") is not None:
            aligned_gt_eval = _filter_window(
                aligned_gt_full,
                float(eval_win["start_acq_s"]),
                float(eval_win["stop_acq_s"]),
            )
        else:
            aligned_gt_eval = aligned_gt_full
        pe, pg, _ = associate_timed(est_eval, aligned_gt_eval)
        physical_metrics = ate_metrics(pe[:, 1:4], pg[:, 1:4])
        physical_metrics["alignment"] = "initialization_reference_fixed"
        physical_metrics["reference_method"] = session_ref.method
    else:
        physical_metrics = {
            "n_pairs": 0,
            "ate_rmse_xy": None,
            "unavailable_reason": session_ref.failure_reason,
        }

    diag_est_aligned, diag_align = yaw_xy_align_diagnostic(
        raw_e[:, 1:4] if len(raw_e) else np.zeros((0, 3)),
        raw_g[:, 1:4] if len(raw_g) else np.zeros((0, 3)),
    )
    diag_metrics = ate_metrics(diag_est_aligned, raw_g[:, 1:4] if len(raw_g) else np.zeros((0, 3)))
    diag_metrics["alignment"] = "diagnostic_full_window_se2"
    diag_metrics["fit"] = diag_align

    rep = {
        "est_samples": int(len(est_full)),
        "gt_samples": int(len(gt_full)),
        "est_duration_s": est_dur,
        "gt_duration_s": gt_dur,
        "temporal_overlap_s": overlap,
        "est_path_length_m": path_length(est_eval),
        "gt_path_length_m": path_length(gt_eval),
        "odom_mean_hz": (len(est_full) / est_dur) if est_dur > 0 else 0.0,
        "evaluation": {
            "policy": eval_policy,
            "est_samples_in_window": int(len(est_eval)),
            "gt_samples_in_window": int(len(gt_eval)),
        },
        "gt_reference": session_ref.to_json(),
        "ate_raw_cross_frame": raw_metrics,
        "ate_physical_reference": physical_metrics,
        "ate_diagnostic_se2": diag_metrics,
        "ate_primary": physical_metrics if session_ref.valid else None,
        "note": (
            "ate_raw_cross_frame is not valid estimation accuracy; "
            "ate_physical_reference is primary when reference resolves."
        ),
        # Legacy readers (pre FRAME-A2) expected a single `ate` block.
        "ate": physical_metrics if session_ref.valid else raw_metrics,
    }

    landmark_stats = None
    lm_path = traj_dir / "landmark_observability.json"
    if lm_path.exists():
        try:
            landmark_stats = json.loads(lm_path.read_text(encoding="utf-8"))
        except Exception:
            landmark_stats = None
    rep["landmark_observability"] = landmark_stats

    out_json = output_dir / "trajectory_metrics.json"
    out_json.write_text(json.dumps(rep, indent=2), encoding="utf-8")
    return rep


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--output-dir", type=Path, required=True)
    args = p.parse_args()
    print(json.dumps(analyze(args.output_dir), indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())