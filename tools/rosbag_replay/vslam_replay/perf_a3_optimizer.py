"""Discrete adaptive search for LSLAM-PERF-A3 (no sklearn)."""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from itertools import product
from pathlib import Path
from typing import Any, Dict, List, Optional, Set, Tuple

import numpy as np

LEVELS = {
    "Sigma_cam_uv": [0.5, 1.0, 3.0, 5.0],
    "Sigma_a": [0.5, 1.0, 1.5, 3.0, 4.5],
    "Sigma_w": [0.1, 0.25, 0.5, 1.0],
    "Sigma_att_update": [0.01, 0.1, 0.3],
}

BASELINE = {
    "Sigma_cam_uv": 1.0,
    "Sigma_a": 1.5,
    "Sigma_w": 0.25,
    "Sigma_att_update": 0.1,
}

WEIGHTS = {
    "physical_xy_rmse_m": 0.45,
    "hf_excess_path_fraction": 0.25,
    "rel_xy_rmse_5s_m": 0.15,
    "post_corner_mean_xy_m": 0.10,
    "final_xy_m": 0.05,
}

RANDOM_SEED = 42
STAGE_A_BUDGET = 16
STAGE_B_BUDGET = 16
STAGE_C_BUDGET = 8
MAX_UNIQUE = 40
CONFIRM_EXTRA = 6


def run_id(p: Dict[str, float]) -> str:
    return (
        f"cam{p['Sigma_cam_uv']:g}_a{p['Sigma_a']:g}_"
        f"w{p['Sigma_w']:g}_att{p['Sigma_att_update']:g}"
    ).replace(".", "p")


def all_configs() -> List[Dict[str, float]]:
    out = []
    for sc, sa, sw, sat in product(
        LEVELS["Sigma_cam_uv"],
        LEVELS["Sigma_a"],
        LEVELS["Sigma_w"],
        LEVELS["Sigma_att_update"],
    ):
        out.append(
            {
                "Sigma_cam_uv": sc,
                "Sigma_a": sa,
                "Sigma_w": sw,
                "Sigma_att_update": sat,
            }
        )
    return out


def _norm_coords(p: Dict[str, float]) -> np.ndarray:
    def ix(key: str, v: float) -> float:
        lv = LEVELS[key]
        j = lv.index(v)
        return j / max(len(lv) - 1, 1)

    return np.array(
        [
            ix("Sigma_cam_uv", p["Sigma_cam_uv"]),
            ix("Sigma_a", p["Sigma_a"]),
            ix("Sigma_w", p["Sigma_w"]),
            ix("Sigma_att_update", p["Sigma_att_update"]),
        ],
        dtype=float,
    )


def maximin_initial(n: int, *, seed: int = RANDOM_SEED) -> List[Dict[str, float]]:
    """Space-filling: baseline + greedy maximin on discrete grid."""
    grid = all_configs()
    rng = np.random.default_rng(seed)
    chosen: List[Dict[str, float]] = [dict(BASELINE)]
    coords = [_norm_coords(chosen[0])]
    remaining = [c for c in grid if run_id(c) != run_id(BASELINE)]
    while len(chosen) < n and remaining:
        best_i = 0
        best_d = -1.0
        for i, cand in enumerate(remaining):
            cc = _norm_coords(cand)
            d = min(float(np.linalg.norm(cc - c)) for c in coords)
            if d > best_d:
                best_d = d
                best_i = i
        pick = remaining.pop(best_i)
        chosen.append(pick)
        coords.append(_norm_coords(pick))
    return chosen[:n]


@dataclass
class OptimizerState:
    path: Path
    completed: Dict[str, Dict[str, Any]] = field(default_factory=dict)
    queue: List[Dict[str, Any]] = field(default_factory=list)
    history: List[Dict[str, Any]] = field(default_factory=list)
    normalization: Dict[str, float] = field(default_factory=dict)
    stage: str = "A"
    adaptive_without_improvement: int = 0
    best_objective: float = field(default_factory=lambda: math.inf)
    early_stopped: bool = False
    confirmation_queue: List[Dict[str, float]] = field(default_factory=list)

    @classmethod
    def load(cls, path: Path) -> "OptimizerState":
        if not path.exists():
            st = cls(path=path)
            initial = maximin_initial(STAGE_A_BUDGET)
            st.queue = [
                {"stage": "A", "reason": "maximin_exploration", "params": p}
                for p in initial
            ]
            evid = path.parent
            (evid / "exploration_matrix_stage_a.json").write_text(
                json.dumps({"seed": RANDOM_SEED, "configs": initial}, indent=2),
                encoding="utf-8",
            )
            return st
        data = json.loads(path.read_text(encoding="utf-8"))
        st = cls(path=path)
        st.__dict__.update(data)
        return st

    def save(self) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.path.write_text(
            json.dumps(
                {k: v for k, v in self.__dict__.items() if k != "path"},
                indent=2,
            ),
            encoding="utf-8",
        )

    def _done_ids(self) -> Set[str]:
        return set(self.completed.keys())

    def _unique_param_ids(self) -> Set[str]:
        return {run_id(r["params"]) for r in self.completed.values() if r.get("params")}

    def note_result(self, rid: str, row: Dict[str, Any], objective: float, healthy: bool) -> None:
        self.completed[rid] = row
        self.history.append(
            {
                "run_id": rid,
                "params": row.get("params"),
                "objective": objective,
                "healthy": healthy,
                "stage": row.get("stage"),
                "reason": row.get("selection_reason"),
            }
        )
        if healthy and objective < self.best_objective:
            if self.best_objective < math.inf:
                imp = (self.best_objective - objective) / max(self.best_objective, 1e-9)
                if imp < 0.02:
                    self.adaptive_without_improvement += 1
                else:
                    self.adaptive_without_improvement = 0
            self.best_objective = objective
        elif healthy:
            self.adaptive_without_improvement += 1

    def set_normalization_from_baseline(self, metrics: dict) -> None:
        if self.normalization:
            return
        acc = metrics.get("accuracy") or {}
        sm = metrics.get("smoothness") or {}
        c0 = (metrics.get("geometry") or {}).get("corner_0") or {}
        self.normalization = {
            "physical_xy_rmse_m": max(acc.get("physical_xy_rmse_m") or 1.0, 0.5),
            "hf_excess_path_fraction": max(sm.get("hf_excess_path_fraction") or 0.05, 0.01),
            "rel_xy_rmse_5s_m": max(acc.get("rel_xy_rmse_5s_m") or 1.0, 0.5),
            "post_corner_mean_xy_m": max(c0.get("post_corner_mean_xy_m") or 1.0, 0.5),
            "final_xy_m": max(acc.get("final_xy_m") or 1.0, 0.5),
        }
        self.save()

    def _surrogate_score(self, cand: Dict[str, float]) -> Tuple[float, float]:
        if not self.normalization:
            return 0.0, 1.0
        objs = []
        coords = []
        for rid, row in self.completed.items():
            m = row.get("metrics")
            if not m or not row.get("healthy"):
                continue
            from vslam_replay.perf_a3_eval import aggregate_objective

            objs.append(
                aggregate_objective(m, self.normalization, WEIGHTS)
            )
            coords.append(_norm_coords(row["params"]))
        if not objs:
            return 0.0, 1.0
        cc = _norm_coords(cand)
        C = np.asarray(coords)
        d = np.linalg.norm(C - cc, axis=1)
        j = int(np.argmin(d))
        pred = float(objs[j])
        spread = float(d[j]) if len(d) else 1.0
        return pred, spread

    def maybe_early_stop(self) -> bool:
        if len(self._done_ids()) < STAGE_A_BUDGET:
            return False
        if self.adaptive_without_improvement >= 8:
            self.early_stopped = True
            return True
        return False

    def plan_next(self) -> Optional[Dict[str, Any]]:
        if self.queue:
            return self.queue.pop(0)
        if self.early_stopped and not self.confirmation_queue:
            return None
        done = self._done_ids()
        n_unique = len(self._unique_param_ids())
        if len(done) >= MAX_UNIQUE + CONFIRM_EXTRA:
            return None

        if self.confirmation_queue:
            p = self.confirmation_queue.pop(0)
            return {"stage": "D", "reason": "confirmation_repeat", "params": p}

        remaining = [
            c for c in all_configs() if run_id(c) not in self._unique_param_ids()
        ]

        if n_unique < STAGE_A_BUDGET:
            return None

        if self.maybe_early_stop() and not self.confirmation_queue:
            self._seed_confirmation()
            if self.confirmation_queue:
                return self.plan_next()
            return None

        if n_unique < STAGE_A_BUDGET + STAGE_B_BUDGET:
            self.stage = "B"
            if not remaining:
                return None
            best_ucb = -1e9
            pick = remaining[0]
            reason = "surrogate_ucb_explore"
            for cand in remaining:
                pred, spread = self._surrogate_score(cand)
                ucb = -pred + 0.35 * spread
                if ucb > best_ucb:
                    best_ucb = ucb
                    pick = cand
            return {"stage": "B", "reason": reason, "params": pick}

        if n_unique < STAGE_A_BUDGET + STAGE_B_BUDGET + STAGE_C_BUDGET:
            self.stage = "C"
            top = sorted(
                [
                    (row.get("objective", 1e9), row["params"])
                    for row in self.completed.values()
                    if row.get("healthy") and row.get("metrics")
                ],
                key=lambda x: x[0],
            )[:3]
            for _, p in top:
                for cand in remaining:
                    dc = np.abs(_norm_coords(cand) - _norm_coords(p)).sum()
                    if 0 < dc <= 0.5:
                        return {"stage": "C", "reason": "pareto_neighbor", "params": cand}
            if remaining:
                return {"stage": "C", "reason": "residual_explore", "params": remaining[0]}
            return None

        if not self.confirmation_queue:
            self._seed_confirmation()
        return self.plan_next()

    def _seed_confirmation(self) -> None:
        top = sorted(
            [
                (row.get("objective", 1e9), row["params"])
                for row in self.completed.values()
                if row.get("healthy")
            ],
            key=lambda x: x[0],
        )[:3]
        self.confirmation_queue.clear()
        rng = np.random.default_rng(RANDOM_SEED + 99)
        for _, p in top:
            for _ in range(2):
                self.confirmation_queue.append(dict(p))
                self.confirmation_queue[-1]["_confirm_seed"] = int(rng.integers(1_000_000))