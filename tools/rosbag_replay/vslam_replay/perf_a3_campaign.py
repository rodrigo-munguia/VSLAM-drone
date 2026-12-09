#!/usr/bin/env python3
"""LSLAM-PERF-A3 adaptive full-rectangle replay campaign."""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
import traceback
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, List

import yaml

REPO = Path(__file__).resolve().parents[3]
EVID = REPO / "docs/evidence/lslam_perf_a3"

FIXED_PARAMS = {
    "Sigma_cam_initial_depth_range": 1.0,
    "Sigma_cam_initial_depth_WOrange": 2.0,
    "Images_minimun_distance_new_points": 10,
    "Visual_delete_Maximun_number_anchors_allowed": 0,
    "Visual_update_attitude_update": True,
}


def write_overlay(path: Path, params: Dict[str, float]) -> None:
    ros = {
        "Sigma_cam_uv": params["Sigma_cam_uv"],
        "Sigma_cam_uv_anchors": params["Sigma_cam_uv"],
        "Sigma_a": params["Sigma_a"],
        "Sigma_w": params["Sigma_w"],
        "Sigma_att_update": params["Sigma_att_update"],
        **FIXED_PARAMS,
    }
    path.write_text(
        yaml.safe_dump({"/EKFslam": {"ros__parameters": ros}}, sort_keys=False),
        encoding="utf-8",
    )


def load_gates() -> dict:
    return json.loads((EVID / "health_gates.json").read_text(encoding="utf-8"))


def lifecycle_schedule_ok(out_dir: Path) -> bool:
    p = out_dir / "trajectories" / "lifecycle_schedule.json"
    if not p.exists():
        return False
    try:
        doc = json.loads(p.read_text(encoding="utf-8"))
        eo = doc.get("exactly_once") or {}
        return bool(eo.get("stop_slam_completed") and eo.get("start_slam_completed"))
    except Exception:
        return False


def health_ok(
    metrics: dict | None,
    gates: dict,
    exit_code: int,
    *,
    lifecycle_ok: bool = False,
) -> tuple[bool, str | None]:
    if exit_code != 0 and gates.get("require_replay_exit_0", True) and not lifecycle_ok:
        return False, "replay_exit_nonzero"
    if not metrics:
        return False, "no_metrics"
    if gates.get("require_init_ok") and not metrics.get("init_ok"):
        return False, "init_failed"
    acc = metrics.get("accuracy") or {}
    sm = metrics.get("smoothness") or {}
    h = metrics.get("health") or {}
    if (acc.get("n_pairs") or 0) < gates.get("min_n_pairs", 0):
        return False, "insufficient_pairs"
    if (h.get("visual_compute_n") or 0) < gates.get("min_visual_compute_n", 0):
        return False, "low_visual_count"
    if (h.get("prop_failure") or 0) > gates.get("max_prop_failure", 0):
        return False, "prop_failure"
    xy = acc.get("physical_xy_rmse_m")
    if xy is not None and xy > gates.get("max_physical_xy_rmse_m", 1e9):
        return False, "xy_divergence"
    hf = sm.get("hf_excess_path_fraction")
    if hf is not None and hf > gates.get("max_hf_excess_path_fraction", 1e9):
        return False, "hf_divergence"
    fr = (sm.get("path_multirate") or {}).get("paired_full_rate") or {}
    ratio = (fr.get("est_m") or 0) / max(fr.get("gt_m") or 1, 1e-9)
    if ratio < gates.get("min_path_ratio_full", 0):
        return False, "path_ratio_low"
    if ratio > gates.get("max_path_ratio_full", 1e9):
        return False, "path_ratio_high"
    return True, None


def _ts() -> str:
    return datetime.now(timezone.utc).astimezone().strftime("%Y-%m-%d %H:%M:%S %z")


def _log(msg: str, *, err: bool = False) -> None:
    stream = sys.stderr if err else sys.stdout
    print(f"[{_ts()}] {msg}", file=stream, flush=True)


def _odom_row_count(path: Path) -> int:
    if not path.is_file():
        return 0
    try:
        with path.open("rb") as f:
            return max(sum(1 for _ in f) - 1, 0)
    except OSError:
        return 0


def _write_status(status_path: Path, doc: Dict[str, Any]) -> None:
    doc = dict(doc)
    doc["updated_at"] = datetime.now(timezone.utc).isoformat()
    status_path.parent.mkdir(parents=True, exist_ok=True)
    status_path.write_text(json.dumps(doc, indent=2), encoding="utf-8")


def _terminate_replay(proc: subprocess.Popen[Any]) -> None:
    if proc.poll() is not None:
        return
    sys.path.insert(0, str(REPO / "tools/rosbag_replay"))
    from vslam_replay.process_control import descendant_pids, terminate_process_group

    try:
        pgid = os.getpgid(proc.pid)
    except (ProcessLookupError, OSError):
        pgid = proc.pid
    extra = descendant_pids(proc.pid)
    survivors = terminate_process_group(pgid, extra_pids=extra, sigint_sec=3, sigterm_sec=3)
    if survivors:
        _log(f"replay survivors after stop: {survivors}", err=True)


def run_replay(
    cmd: List[str],
    cwd: Path,
    *,
    out_dir: Path,
    run_label: str,
    timeout_s: float,
    heartbeat_s: float,
    status_path: Path,
    status_extra: Dict[str, Any],
) -> subprocess.CompletedProcess[List[str]]:
    odom = out_dir / "trajectories" / "localslam_odom.csv"
    t0 = time.time()
    proc = subprocess.Popen(cmd, cwd=str(cwd), start_new_session=True)
    _write_status(
        status_path,
        {
            **status_extra,
            "state": "replay_running",
            "run_id": run_label,
            "replay_pid": proc.pid,
            "elapsed_s": 0.0,
            "odom_rows": 0,
        },
    )
    try:
        while True:
            try:
                rc = proc.wait(timeout=heartbeat_s)
                return subprocess.CompletedProcess(cmd, rc)
            except subprocess.TimeoutExpired:
                elapsed = time.time() - t0
                if elapsed >= timeout_s:
                    _log(f"{run_label}: replay timeout ({timeout_s:.0f}s), terminating", err=True)
                    _terminate_replay(proc)
                    try:
                        proc.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                    return subprocess.CompletedProcess(cmd, 124)
                rows = _odom_row_count(odom)
                _log(
                    f"{run_label}: replay elapsed={elapsed:.0f}s odom_rows={rows} pid={proc.pid}"
                )
                _write_status(
                    status_path,
                    {
                        **status_extra,
                        "state": "replay_running",
                        "run_id": run_label,
                        "replay_pid": proc.pid,
                        "elapsed_s": round(elapsed, 1),
                        "odom_rows": rows,
                    },
                )
    except KeyboardInterrupt:
        _log(f"{run_label}: interrupt received, stopping replay", err=True)
        _terminate_replay(proc)
        raise


def cleanup_survivors_ok(out_dir: Path) -> tuple[bool, list]:
    p = out_dir / "session_termination.json"
    if not p.exists():
        return True, []
    try:
        t = json.loads(p.read_text(encoding="utf-8"))
    except Exception:
        return True, []
    surv = t.get("survivors") or []
    dom = t.get("domain_after_cleanup") or {}
    if surv:
        return False, surv
    if dom.get("occupied"):
        return False, dom.get("conflicts") or []
    return True, []


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--dataset", required=True)
    ap.add_argument("--ros-domain-id", type=int, default=45)
    ap.add_argument("--max-runs", type=int, default=0, help="0 = until budget/early stop")
    ap.add_argument(
        "--heartbeat-s",
        type=float,
        default=30.0,
        help="Progress log interval during each replay",
    )
    args = ap.parse_args()

    sys.path.insert(0, str(REPO / "tools/rosbag_replay"))
    from vslam_replay.perf_a3_eval import aggregate_objective, evaluate_run_a3
    from vslam_replay.perf_a3_optimizer import BASELINE, WEIGHTS, OptimizerState, run_id

    gates = load_gates()
    cfg_path = EVID / "perf_a3_replay.yaml"
    overlay = EVID / "_active_overlay.yaml"
    runs_dir = EVID / "runs"
    runs_dir.mkdir(parents=True, exist_ok=True)
    manifest = EVID / "results.jsonl"
    state = OptimizerState.load(EVID / "optimizer_state.json")
    corner_times = None
    ct_path = EVID / "corner_times.json"

    replay_sh = REPO / "tools/rosbag_replay/replay.sh"
    status_path = EVID / "campaign_status.json"
    healthy_n = sum(1 for r in state.completed.values() if r.get("healthy"))
    _log(
        f"PERF-A3 resume  stage={state.stage}  healthy_completed={healthy_n}  "
        f"results_jsonl={manifest}  heartbeat={args.heartbeat_s}s"
    )
    _write_status(
        status_path,
        {
            "state": "idle",
            "stage": state.stage,
            "healthy_completed": healthy_n,
            "best_objective": state.best_objective,
            "run_id": None,
        },
    )
    n_run_session = 0

    while True:
        if args.max_runs and n_run_session >= args.max_runs:
            break
        item = state.plan_next()
        if item is None:
            _log("optimizer queue empty — campaign finished")
            _write_status(
                status_path,
                {
                    "state": "finished",
                    "stage": state.stage,
                    "healthy_completed": sum(
                        1 for r in state.completed.values() if r.get("healthy")
                    ),
                    "best_objective": state.best_objective,
                    "run_id": None,
                },
            )
            break
        params = item["params"]
        rid = run_id(params)
        if item.get("stage") == "D":
            n_rep = sum(1 for h in state.history if h.get("run_id", "").startswith(rid + "_c"))
            rid = f"{rid}_c{n_rep + 1}"
        out_dir = runs_dir / rid
        if rid in state.completed and (out_dir / "perf_a3_metrics.json").exists():
            prev = state.completed[rid]
            if prev.get("healthy") and prev.get("metrics"):
                _log(f"skip completed {rid}")
                continue
        out_dir.mkdir(parents=True, exist_ok=True)
        write_overlay(overlay, params)
        cmd = [
            str(replay_sh),
            "--dataset",
            args.dataset,
            "--config",
            str(cfg_path),
            "--output-dir",
            str(out_dir),
            "--viewer",
            "none",
            "--rate",
            "1.0",
            "--ros-domain-id",
            str(args.ros_domain_id),
        ]
        seq = healthy_n + n_run_session + 1
        _log(f"[{seq}] START {rid} stage={item.get('stage')} {item.get('reason')}")
        status_extra = {
            "stage": state.stage,
            "healthy_completed": healthy_n,
            "best_objective": state.best_objective,
            "selection_stage": item.get("stage"),
        }
        t0 = time.time()
        proc = run_replay(
            cmd,
            REPO,
            out_dir=out_dir,
            run_label=rid,
            timeout_s=1500,
            heartbeat_s=max(args.heartbeat_s, 5.0),
            status_path=status_path,
            status_extra=status_extra,
        )
        wall = time.time() - t0
        clean_ok, clean_detail = cleanup_survivors_ok(out_dir)
        if not clean_ok:
            _log(f"ABORT cleanup failed: {clean_detail}", err=True)
            _write_status(
                status_path,
                {
                    **status_extra,
                    "state": "aborted",
                    "run_id": rid,
                    "error": str(clean_detail),
                },
            )
            state.save()
            return 3

        row: Dict[str, Any] = {
            "run_id": rid,
            "params": params,
            "stage": item.get("stage"),
            "selection_reason": item.get("reason"),
            "exit_code": proc.returncode,
            "wall_s": wall,
            "output_dir": str(out_dir),
        }
        metrics = None
        odom_csv = out_dir / "trajectories" / "localslam_odom.csv"
        if odom_csv.exists():
            try:
                metrics = evaluate_run_a3(out_dir, corner_times=corner_times)
                row["metrics"] = metrics
                if corner_times is None:
                    corner_times = (metrics.get("geometry") or {}).get("corner_acq_s")
                    if corner_times:
                        ct_path.write_text(json.dumps({"corners": corner_times}, indent=2))
            except Exception as exc:
                row["eval_error"] = str(exc)
                _log(f"{rid}: eval failed: {exc}", err=True)
                traceback.print_exc()
        elif proc.returncode != 0:
            row["failed"] = True

        lc_ok = lifecycle_schedule_ok(out_dir)
        row["lifecycle_schedule_ok"] = lc_ok
        healthy, reject = health_ok(
            metrics, gates, proc.returncode, lifecycle_ok=lc_ok
        )
        row["healthy"] = healthy
        row["reject_reason"] = reject
        obj = 1e9
        if metrics and healthy:
            if run_id(params) == run_id(BASELINE) and not state.normalization:
                state.set_normalization_from_baseline(metrics)
            obj = aggregate_objective(metrics, state.normalization, WEIGHTS)
        row["objective"] = obj
        state.note_result(rid, row, obj, healthy)
        state.save()
        with manifest.open("a", encoding="utf-8") as f:
            f.write(json.dumps(row) + "\n")
        reject_s = f" reject={reject}" if reject else ""
        _log(
            f"[{seq}] DONE {rid} exit={proc.returncode} healthy={healthy} "
            f"obj={obj:.4f} wall={wall:.0f}s{reject_s}"
        )
        _write_status(
            status_path,
            {
                **status_extra,
                "state": "run_recorded",
                "run_id": rid,
                "exit_code": proc.returncode,
                "healthy": healthy,
                "objective": obj,
                "reject_reason": reject,
                "wall_s": round(wall, 1),
            },
        )
        if healthy:
            healthy_n += 1
        n_run_session += 1

    return 0


def _main_entry() -> int:
    status_path = EVID / "campaign_status.json"
    try:
        return main()
    except KeyboardInterrupt:
        _log("Campaign interrupted (Ctrl+C). Safe to resume; reruns incomplete configs.", err=True)
        _write_status(
            status_path,
            {"state": "interrupted", "run_id": None, "error": "KeyboardInterrupt"},
        )
        return 130
    except Exception as exc:
        _log(f"Campaign crashed: {exc}", err=True)
        traceback.print_exc()
        _write_status(
            status_path,
            {"state": "crashed", "run_id": None, "error": str(exc)},
        )
        return 1


if __name__ == "__main__":
    raise SystemExit(_main_entry())