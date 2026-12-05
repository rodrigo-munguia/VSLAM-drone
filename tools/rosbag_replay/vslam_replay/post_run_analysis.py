"""Post-replay trajectory metrics and simple plot."""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np


def load_odom_csv(path: Path) -> np.ndarray:
    if not path.exists():
        return np.zeros((0, 8))
    rows = []
    with path.open(encoding="utf-8") as f:
        r = csv.DictReader(f)
        for row in r:
            rows.append(
                [
                    float(row["t"]),
                    float(row["x"]),
                    float(row["y"]),
                    float(row["z"]),
                ]
            )
    return np.asarray(rows, dtype=np.float64) if rows else np.zeros((0, 4))


def associate(est: np.ndarray, gt: np.ndarray, max_dt: float) -> tuple[np.ndarray, np.ndarray]:
    if len(est) == 0 or len(gt) == 0:
        return np.zeros((0, 3)), np.zeros((0, 3))
    gt_t = gt[:, 0]
    e_xyz, g_xyz = [], []
    for row in est:
        j = int(np.searchsorted(gt_t, row[0]))
        cands = [j]
        if j > 0:
            cands.append(j - 1)
        best, best_dt = None, max_dt
        for k in cands:
            if k < 0 or k >= len(gt):
                continue
            dt = abs(gt_t[k] - row[0])
            if dt <= best_dt:
                best_dt = dt
                best = k
        if best is not None:
            e_xyz.append(row[1:4])
            g_xyz.append(gt[best, 1:4])
    return np.asarray(e_xyz), np.asarray(g_xyz)


def path_length(xyz: np.ndarray) -> float:
    if len(xyz) < 2:
        return 0.0
    d = np.diff(xyz[:, 1:4], axis=0)
    return float(np.linalg.norm(d, axis=1).sum())


def metrics(est: np.ndarray, gt: np.ndarray) -> dict:
    e, g = associate(est, gt, max_dt=0.15)
    if len(e) == 0:
        return {"n_pairs": 0}
    d = e - g
    nrm = np.linalg.norm(d, axis=1)
    nrm_xy = np.linalg.norm(d[:, :2], axis=1)
    nrm_z = np.abs(d[:, 2])
    return {
        "n_pairs": int(len(e)),
        "ate_rmse": float(np.sqrt((nrm**2).mean())),
        "ate_rmse_xy": float(np.sqrt((nrm_xy**2).mean())),
        "ate_rmse_z": float(np.sqrt((nrm_z**2).mean())),
        "final_err_xy": float(nrm_xy[-1]),
        "alignment": "nearest_stamp_max_dt_0.15s_same_frame_assumption",
    }


def maybe_plot(est: np.ndarray, gt: np.ndarray, out_png: Path) -> bool:
    try:
        import matplotlib.pyplot as plt
    except ImportError:
        return False
    if len(est) == 0:
        return False
    fig, ax = plt.subplots(figsize=(7, 6))
    ax.plot(est[:, 1], est[:, 2], label="LocalSLAM", linewidth=1.0)
    if len(gt) > 0:
        ax.plot(gt[:, 1], gt[:, 2], label="GT", linewidth=0.8, alpha=0.7)
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.legend()
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, dpi=120)
    plt.close(fig)
    return True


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


def analyze(output_dir: Path) -> dict:
    est = load_odom_csv(output_dir / "trajectories" / "localslam_odom.csv")
    gt = load_odom_csv(output_dir / "trajectories" / "ground_truth_odom.csv")
    est_dur = float(est[-1, 0] - est[0, 0]) if len(est) > 1 else 0.0
    gt_dur = float(gt[-1, 0] - gt[0, 0]) if len(gt) > 1 else 0.0
    overlap = 0.0
    if len(est) > 0 and len(gt) > 0:
        lo = max(float(est[0, 0]), float(gt[0, 0]))
        hi = min(float(est[-1, 0]), float(gt[-1, 0]))
        overlap = max(0.0, hi - lo)
    odom_hz = (len(est) / est_dur) if est_dur > 0 else 0.0
    eval_win = _read_eval_window(output_dir)
    est_eval = est
    gt_eval = gt
    eval_policy = {
        "mode": "full_recording",
        "alignment": "nearest_stamp_max_dt_0.15s_same_frame_no_umeyama",
    }
    if eval_win and eval_win.get("start_acq_s") is not None:
        t0 = float(eval_win["start_acq_s"])
        t1 = float(eval_win["stop_acq_s"])
        est_eval = _filter_window(est, t0, t1)
        gt_eval = _filter_window(gt, t0, t1)
        eval_policy = {
            "mode": "recorded_slam_window",
            "start_acq_s": t0,
            "stop_acq_s": t1,
            "alignment": (
                "odom/GT header stamps in acquisition seconds; "
                "direct position difference in recorded world frame; "
                "no scale or SE(3) alignment; estimator init reference at start_slam"
            ),
        }
    landmark_stats = None
    lm_path = output_dir / "trajectories" / "landmark_observability.json"
    if lm_path.exists():
        try:
            landmark_stats = json.loads(lm_path.read_text(encoding="utf-8"))
        except Exception:
            landmark_stats = None
    rep = {
        "est_samples": int(len(est)),
        "gt_samples": int(len(gt)),
        "est_duration_s": est_dur,
        "gt_duration_s": gt_dur,
        "temporal_overlap_s": overlap,
        "est_path_length_m": path_length(est),
        "gt_path_length_m": path_length(gt),
        "odom_mean_hz": odom_hz,
        "ate": metrics(est, gt),
        "ate_association": "nearest_stamp_max_dt_0.15s_no_umeyama",
        "evaluation": {
            "policy": eval_policy,
            "est_samples_in_window": int(len(est_eval)),
            "gt_samples_in_window": int(len(gt_eval)),
            "ate_in_window": metrics(est_eval, gt_eval),
        },
        "landmark_observability": landmark_stats,
    }
    plotted = maybe_plot(est, gt, output_dir / "trajectory_xy.png")
    rep["trajectory_plot"] = str(output_dir / "trajectory_xy.png") if plotted else None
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