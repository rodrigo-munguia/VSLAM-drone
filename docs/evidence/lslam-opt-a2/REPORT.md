# LSLAM-OPT-A2 — Controlled estimation performance assessment

**Slice:** LSLAM-OPT-A2  
**Module:** LocalSLAM  
**Predecessor:** LSLAM-OPT-A1 (PASS)  
**Date:** 2026-12-24  

| Verdict class | Result |
|---------------|--------|
| **Experimental process (acceptance)** | **PASS** — controlled, reproducible A/B comparison with identical inputs/config |
| **Comparative trajectory performance** | **B slightly worse** on this dataset (~+6% XY ATE RMSE vs A) |
| **Recommendation for LSLAM-OPT-A3** | **GO** — investigate noise / consistency calibration; **do not** restore the incorrect Jacobian |

Improved RMSE is **not** required for PASS. A1 established mathematical correctness; this slice characterizes practical effects only.

---

## 1. Executive summary

Two LocalSLAM binaries were compared on the same prepared UAV Accelerator B1 bag:

- **A:** pre-A1 production Jacobian (`af48a7a` worktree install).
- **B:** A1-corrected discrete prior-state Jacobian (current working-tree install).

Identical bag, replay config, effective estimator YAML (byte-identical), lifecycle window, rate, and behavior-neutral diagnostics (`LSLAM_TIME_DIAG`, `LSLAM_DYNAMIC_DIAG`, `LSLAM_VISUAL_PROFILE`).

**Accuracy (physical-reference ATE):** B XY/XYZ RMSE ≈ **+0.88 m** (~**+6.0%**) vs A; Z essentially unchanged; endpoint XY nearly equal (~+6 cm).

**Covariance:** B position marginals are **substantially tighter** (median \(P_{xx}\) ≈ **0.56×** A; median \(P_{zz}\) ≈ **0.39×** A). Attitude diagonals also shrink.

**Visual / map:** Frame consume counts, match rates, accepted visual updates, and peak map size are **nearly identical** (within ~0.5–2%).

**Compute:** Visual and EKF-step timing remain comparable (visual p95 ~30–32 ms).

**Interpretation:** Corrected \(F\) changes covariance propagation → measurement gains / corrections diverge (~1.6 m RMSE between A and B state trajectories) even though the **nominal** free-motion mean map is unchanged (A1). On historically tuned noise, the corrected filter is more confident and slightly less accurate here. That is **not** grounds to revert A1.

---

## 2. Baseline and candidate revisions

| Variant | Source | Install | `liblocalslam_component.so` SHA256 (prefix) | Size |
|---------|--------|---------|-----------------------------------------------|-----:|
| **A** original Jac | git worktree @ `af48a7a` | `artifacts/tmp/lslam-opt-a2/install_A` | `fb7649c1…b4a742fa` | 128045776 |
| **B** A1 corrected | working tree (uncommitted A1) | `artifacts/tmp/lslam-opt-a2/install_B` | `68b1c536…83ef5499` | 128106000 |

Repo HEAD for both builds: `af48a7a101348ecacf892056319d1040fd1884b8`.  
B differs from A **only** by the A1 LocalSLAM prediction Jacobian / prior-state evaluation changes (plus A1 regression test hooks). Provenance: `tables/provenance_{A,B}.json`, `variant_diff_fingerprint.txt`, `initial_status.txt`.

No permanent production switch for the incorrect Jacobian was introduced. No noise retuning. No NAM/VMT/GlobalSLAM changes.

---

## 3. Dataset provenance and validation

| Item | Value |
|------|-------|
| Dataset | UAV Accelerator **B1** prepared bag |
| Path | `/home/rmung/DEV/projects/uav_accelerator/runtime/slam_runs/reference/b1-20261202-160304/prepared_b1c/bag` |
| Duration | ≈ 309.5 s acquisition span |
| GT | `/slam/truth/odom` |
| Sensors | cam2, attitude, range, altitude, `/tf_static` |
| Mission | Rectangle with translation, heading changes, hovers (~50×150 m @ 50 m) |
| Lifecycle | `flight_events.csv` → enable ≈ 96.66 s, stop ≈ 307.68 s |
| Replay config | `tools/rosbag_replay/config/uav_accelerator_b1c_prepared.yaml` |
| Estimator params | `config/quad_params_no_velocity_tfa300l.yaml` (via effective YAML) |
| Preflight | `preflight_validate.log` — PASS with known `CAM_PERIOD` warning (mean 0.072 s vs configured 0.033 s) |

**Why B1:** Present on disk; REPLAY-validated prepared bag; synchronized GT; covers translation, turns, and hover.  

**Not used as primary:** Native **rect75 / TIME-E3** package — **absent** locally (`docs/evidence/lslam_time_e3/` missing; dataset store not mounted). Documented as a coverage limitation, not silently substituted.

**Limitations:** Single short reference flight; not the long TIME-E3 validator; camera period mismatch warning; playback at **rate 2.0** (wall ≈ 155 s) can introduce mild scheduling nondeterminism (see §5).

---

## 4. Experimental configuration and reproducibility

```bash
# Builds (once)
git worktree add artifacts/tmp/lslam-opt-a2/worktree_A af48a7a
touch artifacts/tmp/lslam-opt-a2/worktree_A/COLCON_IGNORE
# A from worktree → install_A; B from main tree → install_B
# (see artifacts/tmp/lslam-opt-a2/build_{A,B}.log)

RATE=2.0 docs/evidence/lslam-opt-a2/run_ab_replay.sh A
RATE=2.0 docs/evidence/lslam-opt-a2/run_ab_replay.sh B
python3 docs/evidence/lslam-opt-a2/analyze_ab.py
```

Controls verified:

- Same bag + config + rate.
- Effective LocalSLAM YAML **byte-identical** (`b34cf192b899e99b…`).
- Same calibration / lifecycle events.
- Variant selected only via `VSLAM_LOCALSLAM_SETUP`.
- Diagnostics optional via env (no estimator math changes).

Large outputs: `artifacts/experiments/lslam-opt-a2/run_{A,B}/` (see `ARTIFACT_LOCATIONS.txt`).

---

## 5. Comparative accuracy

Physical-reference ATE (`trajectory_metrics.json` → `ate_physical_reference`; initialization-fixed Webots/estimator reference — **not** raw cross-frame):

| Metric | A | B | B − A |
|--------|--:|--:|------:|
| RMSE XY [m] | 14.669 | 15.553 | **+0.884** (+6.0%) |
| RMSE Z [m] | 0.350 | 0.347 | −0.002 |
| RMSE XYZ [m] | 14.673 | 15.557 | +0.884 |
| Final err XY [m] | 12.812 | 12.874 | +0.063 |
| Final err XYZ [m] | 12.830 | 12.893 | +0.062 |
| Associated pairs | 5240 | 5213 | −27 |

Absolute errors are large on this bag for both variants (scale of rectangle flight / historical tuning); the **delta** is the A2 signal.

**A↔B state divergence** (time-associated estimate poses): RMSE **1.57 m**, median **1.59 m**, max **2.63 m** — confirms covariance-path differences drive distinct closed-loop corrections.

**Attitude / velocity GT errors:** Odometry quaternions recorded; raw-frame yaw RMSE is reported only as diagnostic in analyzer (prefer physical pose ATE). Body-velocity GT not used as primary (params: no velocity update).

Plots: `plots/xy_trajectories_ab.png`, `plots/error_timeseries_ab.png`.

**Nondeterminism:** Processed frame/odom counts differ slightly (~0.5%) at rate 2.0 under load. Not large enough to explain the +0.88 m ATE gap, but prevents claiming bit-identical measurement sequences. Rate-1.0 repeat would tighten this (deferred).

---

## 6. Covariance and statistical consistency

From `LSLAM_DYNAMIC_DIAG` after-update rows (behavior-neutral):

| Marginal (median) | A | B | B/A |
|-------------------|--:|--:|----:|
| \(P_{xx}\) | 0.0265 | 0.0149 | **0.56** |
| \(P_{yy}\) | 0.0272 | 0.0156 | 0.57 |
| \(P_{zz}\) | 0.00804 | 0.00315 | **0.39** |
| \(P_{\phi\phi}\) | 1.1e-6 | 3.9e-7 | 0.35 |

Plots: `plots/covariance_3sigma_ab.png`, `plots/error_sigma_{A,B}.png`.

**Coverage / NEES / NIS:** Full NIS and rigorous NEES were **not** available from production innovation logs (dynamic_diag `inov_rms` unused on these stages). An index-aligned raw-frame 3σ attempt in `coverage_approx` is **invalid for acceptance** (raw cross-frame median error ~150 m vs physical ATE ~15 m). Treat only physical-reference ATE and diag \(P\) marginals as primary evidence.

**Reading:** Corrected discrete \(F\) (especially \(F_{pp}=I\) and \(\Delta t\)-scaled couplings) changes how uncertainty accumulates. Empirically B is **more confident**. With historically tuned \(\sigma_w,\sigma_a\) and measurement sigmas, that can increase update aggressiveness and slightly degrade ATE — consistent with “math fix ≠ free accuracy win.”

---

## 7. Visual estimation and mapping

| Quantity | A | B |
|----------|--:|--:|
| Frames consumed (time_diag) | 2898 | 2912 |
| Visual profile rows | 2879 | 2893 |
| Mean matches / frame | 56.8 | 56.8 |
| Accepted visual updates (profile flag sum) | 2879 | 2893 |
| Mean anchors | 47.2 | 47.3 |
| Max anchors | 54 | 55 |
| Max landmark cloud points | 187 | 191 |
| Max tracked 2D features | 183 | 181 |
| Max \(x\) length (state dim proxy) | 424 | 436 |

**Conclusion:** No material change in gating/association/landmark management at this scale. ATE delta is **not** explained by a collapsed map or lost vision.

---

## 8. Computational performance

| Timing | A | B |
|--------|--:|--:|
| Visual mean / p95 / max [ms] | 22.7 / 29.2 / 234.6 | 22.9 / 30.1 / 220.3 |
| EKF step mean / max [ms] | 4.68 / 234.6 | 4.73 / 220.3 |
| Visual profile total_ms median / p95 | 21.5 / 29.8 | 21.5 / 31.5 |

No meaningful compute regression attributable to the Jacobian fix. Peak map size similar (§7).

---

## 9. Interpretation (mechanism)

1. **Direct:** Correct \(F\) changes \(P\) propagation (observed tighter position/attitude diagonals on B).
2. **Indirect:** Different \(P\) → different Kalman gains → divergent corrected trajectories (~1.6 m A↔B), despite identical nominal \(f_d\).
3. **Tuning mismatch:** Process/measurement noise were tuned under the **broken** Jacobian; B may be overconfident relative to residual model/sensor error on B1.
4. **Dataset limits:** One bag, rate 2.0, no rect75, approximate consistency metrics only.

**Do not restore the incorrect Jacobian** to chase the lower A RMSE on B1.

---

## 10. Observed regressions and plausible mechanisms

| Observation | Plausible mechanism |
|-------------|---------------------|
| +6% XY ATE on B | Overconfident \(P\) → larger corrections / different visual-navigation coupling |
| Tighter \(P\) on B | Discrete \(F\) with \(I+\Delta t(\cdot)\) vs continuous/hybrid broken \(F\) |
| Similar visual counts | Gating thresholds not near a cliff on this flight |
| Slight count mismatch A vs B | Real-time scheduling at rate 2.0 |

---

## 11. Limitations and unresolved questions

- Single dataset; no TIME-E3 rect75 confirmation.
- Rate 2.0 nondeterminism not fully quantified with repeats.
- No formal NIS/NEES with pre-gating innovations.
- Absolute ATE remains large for both — unrelated systemic issues (init, scale, vision, altitude) still dominate.
- Velocity error vs GT not a primary metric under this param set.

---

## 12. Recommendation for LSLAM-OPT-A3

**GO for LSLAM-OPT-A3** focused on **consistency-aware noise / uncertainty calibration** (and optionally rate-1.0 + rect75 confirmation), **keeping the A1 Jacobian**.

Suggested A3 themes (not executed here):

1. Identify which process/measurement sigmas were compensating for the broken \(F\).
2. Re-evaluate \(\sigma_w,\sigma_a\) and visual/attitude measurement noise using NEES/NIS on held-out flights **without** reverting A1.
3. Repeat A/B at rate 1.0 and on rect75 when available.
4. Optional: prediction-only (no visual) A/B to isolate pure covariance growth.

---

## 13. Files created (this slice)

**Evidence / tooling (no production math):**

- `docs/evidence/lslam-opt-a2/REPORT.md` (this file)
- `docs/evidence/lslam-opt-a2/run_ab_replay.sh`
- `docs/evidence/lslam-opt-a2/analyze_ab.py`
- `docs/evidence/lslam-opt-a2/tables/*`, `plots/*`
- `docs/evidence/lslam-opt-a2/initial_status.txt`, `variant_diff_fingerprint.txt`, …

**Runtime (untracked artifacts):**

- `artifacts/tmp/lslam-opt-a2/{worktree_A,build_*,install_*}`
- `artifacts/experiments/lslam-opt-a2/run_{A,B}/`

**Production estimator:** unchanged beyond existing A1 working-tree corrections (preserved).

---

## Concise technical summary

- **Process PASS:** Dual-install A/B on B1 prepared bag; identical effective YAML; provenance recorded.
- **Accuracy:** B (corrected) XY ATE RMSE **15.55 m** vs A **14.67 m** (+6%); Z ~equal; endpoint ~equal.
- **Uncertainty:** B median \(P_{xx}/P_{zz}\) **~0.56× / 0.39×** of A; A↔B pose RMSE **1.57 m**.
- **Vision/perf:** Essentially unchanged.
- **A3 GO:** Calibrate noise/consistency under correct \(F\); never restore broken Jac for RMSE.
- **No commit/push.**
