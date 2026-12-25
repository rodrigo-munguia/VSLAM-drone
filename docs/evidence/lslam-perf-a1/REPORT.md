# LSLAM-PERF-A1 — Computational cost audit and optimization opportunity assessment

**Slice:** LSLAM-PERF-A1  
**Module:** LocalSLAM  
**Baseline commit:** `e3bfb347070d2e0b5b633cf799a9be4c544f7a24` (quaternion default)  
**Date:** 2026-12-25  
**Verdict:** **PASS** (audit complete; production optimizations **not** implemented)  
**Recommendation:** **GO** for first implementation slice **PERF-I1** (visual correction matrix equivalence: reuse `H_P` / block-wise `W`, RANSAC hyp block `P*Hᵀ`)

**No commit / no push.** No production estimator math changes.

**Tables:** [`tables/`](tables/) · **Plots:** [`plots/`](plots/) · **Scripts:** [`scripts/`](scripts/) · **Logs:** [`logs/`](logs/)

---

## 1. Executive summary and verdict

LocalSLAM visual latency on the A8 quaternion Earth-oval workload is ~**23 ms median** (QUAD-Q), of which:

| Stage | Median | Share of total |
|-------|-------:|---------------:|
| Correction (1-Point RANSAC + Kalman) | **12.3 ms** | **54%** |
| Match (ORB detect + FLANN + project) | 6.1 ms | 27% |
| Init | 4.4 ms | 20% |
| Delete | 0.12 ms | &lt;1% |

Nested: ORB `detectAndCompute` ≈ **4.2 ms** inside match (~68% of match); detect inside init ≈ **3.8 ms**.

Source audit shows the correction path already reuses `H_P = H*P` for `P ← P − K H_P`, but still recomputes **`P*H.t()`** for `K`, builds **dense** `H`/`Hi` with mostly zeros, grows `H`/`R` by `resize`, and runs RANSAC hypotheses as **`Hi(2×n)*P`**. Isolated Armadillo kernels (RelWithDebInfo-class `-O2`, same host) show:

- Reuse `K = H_P.t()*inv(S)`: **~1.3×** Kalman kernel (exact equivalence).
- Block-wise `W = P[:,robot] Hrᵀ + P[:,lm] Hlᵀ`: **~2×** batch Kalman; **~30×** per-hypothesis at `n≈313`.
- At production-like `N=100`, `M=40–60`, current Kalman kernel alone is **7.6–11.5 ms** — consistent with A8 `correct_ms≈12 ms` once RANSAC hyps + two batch updates are included.

**Class A** matrix-structure and allocation work dominates the roadmap. Feature-detector policy changes are **Class C** and deferred. Reference **netlib BLAS** (OpenBLAS not installed) is a deployment amplifier, not a code defect.

---

## 2. Initial repository and build status

| Item | Value |
|------|-------|
| HEAD | `e3bfb34` quaternion default baseline |
| Working tree at audit start | clean |
| Build | `CMAKE_BUILD_TYPE=RelWithDebInfo` |
| Compiler | g++ 13.3.0 |
| Armadillo | 12.6.7 (`ARMA_USE_BLAS`, `ARMA_USE_LAPACK`) |
| OpenCV | 4.6.0 (TBB parallel framework; `getNumThreads()=24`) |
| BLAS/LAPACK | **netlib reference** via Debian alternatives (`libblas.so.3.12.0`, `liblapack.so.3.12.0`); **OpenBLAS not installed** |
| CPU | Intel Core Ultra 9 275HX, 24 cores, x86_64, AVX2/AVX-VNNI |
| Existing profile | `LSLAM_VISUAL_PROFILE` → `visual.csv` (PERF-W1) |
| `perf` sampling | **blocked** (`perf_event_paranoid=4`) |
| Production optimizations | **none** |

See [`logs/initial_status.txt`](logs/initial_status.txt).

---

## 3. Hardware and numerical backend configuration

- Desktop-class AVX2 host; OpenCV TBB can oversubscribe vs LocalSLAM `OpenCV_num_threads` (production YAML often `1`).
- Matrix kernels in this audit use default Armadillo→netlib BLAS; absolute ms are host-specific; **speedup ratios** are the portable signal.
- Raspberry Pi 5 / ARM64: same Class A structure wins apply; absolute gaps likely larger under weaker BLAS/SIMD. No Pi measurement in this slice.

---

## 4. Complete computational pipeline inventory

Machine-readable: [`tables/computational_inventory.csv`](tables/computational_inventory.csv).

**Active UAV cycle (timestamp-driven, quat default):** sensor callbacks → pending slots → measurement-time predict → attitude / altitude / XY / speed / range (≤1 each) → visual `Visual_update_e` → publish odom/map/diagnostics.

**Inactive / legacy (not profiled deeply):** `prediction_quat_noise_driven` (quarantined), differential / `odometry_vw` predictors (Euler-only).

---

## 5. Visual pipeline decomposition

Production sequence (`Visual_update_e`):

1. `Visual_delete_feats`
2. Init (`undelayed_range` / `delayed` / anchors) — includes nested ORB for init (`detect_init_ms`)
3. `Visual_match_feats` → ORB(1000)+FLANN LSH + projection/FOV (`detect_match_ms` nested)
4. If `n_matches > 3` and `Visual_update_use_1RANSAC_for_validation` (true in TFA300-L YAML):
   - `Visual_update_One_Point_ransac_hypotheses_e` (up to 100 adaptive hyps)
   - Low-innovation batch `Visual_update_One_Point_ransac_e`
   - Rescue high-innovation
   - High-innovation batch update  
   Else: `Visual_update_WO_val`

**Already present optimizations:**

- Match path builds `Rn2r` / `Rn2c` **once** per frame.
- Batch update uses `H_P = H*P` then `P = P - K*H_P` (avoids second `H*P`).
- Prediction uses **static landmark** structure (`Jfx` on robot block + cross terms only).
- `visual_profile` env-gated, buffered CSV (no per-frame fstream on hot path).

**Clear inefficiencies:** see §19 / opportunity IDs PERF-A1…A16. Unused `FEAT::duv_*` cache and per-hyp matched-index rebuild (PERF-A15/A16); With_validation skips all correction when planar speed is below threshold (WO still updates anchors).

---

## 6. Operational workload characterization

From retained A8 artifacts (`artifacts/experiments/lslam-quat-a8/`, quaternion primary):

| Run | Frames | N_lm med/max | n_matches med | total med/p95 | correct med |
|-----|-------:|-------------:|--------------:|--------------:|------------:|
| QUAD-Q | 9594 | 101 / 122 | 47 | 22.7 / 28.5 | 12.3 |
| FW-Q | 2194 | 103 / 121 | 52 | 24.5 / 31.4 | 13.9 |

Image **400×240**. Peak landmarks ~120–167 (A8 report). `accepted` column is a **0/1 correction-ran flag**, not inlier count.

---

## 7. Runtime profiling methodology

1. **Operational:** A8 `visual.csv` stage timers (`steady_clock`, env-gated).
2. **Isolated kernels:** `scripts/matrix_kernel_bench.cpp` → production-pattern vs reuse/block/solve; SPD-ish `P` with approximate quat radial null; sparse-like visual `H`.
3. **Source structure audit** of visual/predict/attitude/normalize paths.
4. **Not obtained:** `perf` call graphs (kernel restriction); Callgrind/heaptrack not required after kernel+CSV sufficiency; no new Webots campaign (A8 reuse).

Instrumentation overhead of existing visual profile: disabled by default; when enabled, mutex-buffered rows — A8 ran with it on; treat absolute times as upper-bound production.

---

## 8. Function-level CPU profiling results

**Blocked:** Linux `perf` (`perf_event_paranoid=4`). Documented in [`logs/perf_stat_kernel.txt`](logs/perf_stat_kernel.txt).

Substitute: stage timers + isolated kernel costs attributed to `H*P`, `P*H.t()`, `inv(S)`, dense vs block hypothesis updates.

---

## 9. Stage-level latency breakdown

[`tables/stage_timing_summary.csv`](tables/stage_timing_summary.csv) · plots `*_stage_breakdown.png`.

QUAD-Q median stack: correct 12.3 + match 6.1 + init 4.4 + delete 0.12 ≈ 22.9 ms (matches total 22.7 within nesting/overlap).

---

## 10. Visual prediction and matching findings

- Projection loop reuses camera rotation; **recomputes `Tn2c` every landmark** (PERF-A5).
- No per-landmark predicted covariance / elliptical search in match path — FOV + descriptor ratio test (policy preserved).
- ORB+FLANN dominate match stage (Class C to change detector).
- `FeatPrediction` / `Jac_visual_uv_XYZ` rebuild geometry per hypothesis/observation (PERF-A12 with A2).

---

## 11. Visual correction matrix-operation findings

**Production pattern** (`WO` and `With` validation):

```text
H_P = H * P
S   = H_P * H.t() + R
K   = P * H.t() * inv(S)     // recomputes P*H.t()
P   = P - K * H_P            // already reuses H_P
```

`inv_sympd` is commented out. `H`/`R` grown via `resize` per observation.

**Isolated (N=100 → n=313, M=40):** current **7.60 ms**; reuse **5.70 ms (1.33×)**; block **3.38 ms (2.24×)**; numerical `‖K₁−K₂‖_F = 0` for reuse.

---

## 12. RANSAC findings

Hypotheses: `FeatPrediction` → `H_P=Hi*P` → `K=P*Hi.t()*inv(Si)` → state-only `xi` (covariance not updated per hyp) → `Find_matches_below_a_treshold` reprojects all matches.

Isolated **30 hyps @ n=313:** dense **6.9 ms**; block **W** **0.23 ms (~30×)**. This is the largest Class A lever inside `correct_ms`.

Policy (thresholds, adaptive `n_hyp`, li/hi split) **unchanged** in recommendations.

---

## 13. Quaternion-specific computational findings

- Post-correction `normalize_quaternion_state_covariance`: **full `P_new = P` copy** then q-block rewrite (PERF-A6).
- Attitude update: **full `x`/`P` backup** every attempt for atomicity (PERF-A7).
- A8 Euler vs Quat visual totals differ by ~**0.2 ms** — quat overhead not the visual bottleneck on this host.
- Output Euler conversion at Robotstate/diag boundaries is negligible vs visual GEMM.

Do **not** remove normalization; optimize **how** covariance blocks are updated.

---

## 14. Prediction and auxiliary correction findings

Supplementary non-visual audit: aux paths use dense `H*P` despite selector `H` (PERF-A13); predict rollback copies full `P` (PERF-A14); `dynamic_diag` `comp_ms` never written (always 0).

- Quat/Euler `noise_driven` prediction already updates robot block + robot–landmark cross; landmark–landmark static (good).
- Aux corrections: small `H`, still `O(n²)` dense `P` update + optional full backups / normalize.
- Cumulative AHRS-rate cost secondary to visual on A8, but full-`P` copies scale poorly with map size.

`dynamic_diag` `comp_ms` / `pred_dt` were **zero** in A8 CSVs (timer not populated) — incomplete; do not use as stage truth.

---

## 15. Feature initialization and map management findings

- Init includes nested ORB (~85% of `init_ms`).
- Covariance augmentation uses `dh_dx*P` patterns; delete path small median cost but can be `O(n²)` when shrinking.
- Opportunities: reserve/capacity; batch augment (Class A only if uncertainty semantics preserved) — lower priority than visual correction.

---

## 16. Memory allocation and copying findings

| Pattern | Where | Scale |
|---------|-------|-------|
| Dense `H` zeros + resize growth | visual batch | `O(M n)` store + realloc |
| Full `P` copy | quat normalize, attitude backup | `O(n²)` |
| ORB keypoint/descriptor mats | match/init | per frame |
| Hypothesis `Hi(2×n)` | RANSAC | per hyp |

At `n=313`, full `P` ≈ 313² × 8 ≈ **780 KB** per copy.

---

## 17. ROS, diagnostics and publication overhead

- Image convert profiled separately (`LSLAM_CONVERT_PROFILE`); not dominant vs 23 ms visual in prior PERF-W1 class work.
- Plot2 rendering excluded from estimator attribution; A8 used Plot2 for validation only.
- Do not use Webots wall-clock as LocalSLAM cost.

---

## 18. Computational scaling experiments

[`tables/scaling_results.csv`](tables/scaling_results.csv) · [`plots/kernel_scaling.png`](plots/kernel_scaling.png) · [`logs/kernel_bench.txt`](logs/kernel_bench.txt)

| N | n | M | cur ms | reuse ms | block ms |
|--:|--:|--:|-------:|---------:|---------:|
| 50 | 163 | 40 | 2.43 | 1.88 | 1.31 |
| 100 | 313 | 40 | 7.60 | 5.70 | 3.38 |
| 100 | 313 | 60 | 11.5 | 8.68 | 5.73 |
| 150 | 463 | 60 | 23.7 | 17.4 | 10.8 |
| 250 | 763 | 80 | 80.9 | 54.9 | 32.3 |

Empirical: cost grows ~linear–quadratic in `n` and roughly linear in `M` for dense `H*P` / `P*H.t`.

A8 in-flight `correct_ms` vs `N` fit is weak (narrow N range); kernels are the scaling authority.

---

## 19. Isolated candidate optimization experiments

| Candidate | Equivalence | Error | Speedup (repr.) |
|-----------|-------------|------:|----------------:|
| `K=H_P.t()*inv(S)` vs `P*H.t()*inv(S)` | exact (same expression) | 0 | ~1.3× |
| `solve(S,·)` vs `inv(S)` | numerical Class B | — | ~1.0–1.4× after reuse |
| Block `W` vs dense `H*P` | exact if blocks match sparsity | 0 in fixture | ~2× batch; ~30× hyp |

All outside operational estimator. **No production promotion.**

---

## 20. Ranked optimization opportunity matrix

Full CSV: [`tables/optimization_opportunities.csv`](tables/optimization_opportunities.csv).

**Top 10 (priority order):**

| ID | Class | Proposal | Isolated / estimated e2e |
|----|-------|----------|---------------------------|
| PERF-A2 | A | Block-wise hyp `P*Hᵀ` | ~30× hyp; **~3–6 ms/frame** |
| PERF-A3 | A | Block-wise batch `W` | ~2× Kalman; **~3–5 ms/frame** |
| PERF-A1 | A | Reuse `H_P.t()` for `K` | ~1.3× Kalman; **~1–3 ms/frame** |
| PERF-A4 | A | Preallocate `H`/`R` | **~0.5–1.5 ms** |
| PERF-A12 | A | Cache `Rn2r`/cam into FeatPrediction | folded into A2 |
| PERF-A6 | A | In-place quat cov normalize | copy elim |
| PERF-A7 | A/B | Slimmer attitude rollback | aux path |
| PERF-A9 | B | OpenBLAS deploy A/B | potentially large |
| PERF-A8 | B | `solve`/`chol` for `S` | small–moderate |
| PERF-A5 | A | Hoist `Tn2c` | &lt;1 ms |

Class C (deferred): ORB/FLANN policy, map-size limits, sparsified `P`, Joseph form — **out of scope**.

---

## 21. Estimated practical performance benefits

Conservative stack if PERF-A1+A2+A3 land with verification:

- A8-like frame: `correct_ms` 12 → **~5–7 ms** plausible (not guaranteed until integrated).
- Total visual ~23 → **~15–18 ms** median class target on this host/BLAS — still leaves ORB~4 ms untouched.
- Do **not** claim end-to-end from kernels alone without a follow-up measured flight.

---

## 22. Proposed incremental implementation roadmap

### PERF-I1 (recommended first) — Visual EKF matrix equivalence

- **Scope:** `ekf_visual_update_WO_validation.cpp`, `ekf_visual_update_With_validation.cpp` (hyp + batch), shared helper for `W=P Hᵀ` block form; optional `K=H_P.t()*inv/solve`.
- **Motivation:** 54% of visual time; measured kernel wins; Class A.
- **Risk:** medium (indexing bugs) → strong numerical fixtures + A8-like smoke.
- **Acceptance:** frobenius parity on K/P; CTest 47/47; visual median improve on fixed bag/replay or short oval without accuracy regression.

### PERF-I2 — Allocation / quat normalize / attitude backup

- In-place normalize; preallocate H/R; success-path backup avoidance.

### PERF-I3 — Backend / deploy experiment

- Controlled OpenBLAS vs netlib A/B (ops, not estimator redesign).

### PERF-I4 — Frontend (only if I1–I3 insufficient)

- Class C detector/match policy — product decision.

---

## 23. Build and regression results

- **No production source modifications** in this audit (evidence/scripts only).
- Baseline `e3bfb34` already **47/47** CTest from CLOSE.
- Re-run not required for behavior change; recommended before PERF-I1 lands.

NAM / VMT / GlobalSLAM: untouched.

---

## 24. Exact files created or modified

**Created under `docs/evidence/lslam-perf-a1/`:**

- `REPORT.md` (this file)
- `scripts/matrix_kernel_bench.cpp`
- `tables/{computational_inventory,stage_timing_summary,scaling_results,optimization_opportunities,a8_stage_timing_summary,kernel_*}.csv/json`
- `plots/*`
- `logs/{initial_status,kernel_bench,perf_stat_kernel}.txt`

**Production LocalSLAM sources:** unchanged.

---

## 25. Remaining limitations and profiling blockers

1. `perf` / hardware counters unavailable (`perf_event_paranoid=4`).
2. No new live Webots profile with Plot2 off (A8 CSV reused; sufficient for ranking).
3. `dynamic_diag` stage `comp_ms` not populated — incomplete aux timing.
4. Kernel absolute ms use netlib BLAS; ratios preferred.
5. RANSAC hyp count adaptive — isolated 30-hyp fixture is representative, not exact per frame.
6. End-to-end speedup estimates are **bounded guesses** pending PERF-I1 measurement.

---

## 26. GO/NO-GO for first optimization implementation slice

| Gate | Result |
|------|--------|
| Inventory + visual decomposition | PASS |
| Representative quat workload timing | PASS (A8) |
| Bottleneck quantification | PASS (correction 54%; RANSAC+Kalman) |
| Matrix structure investigation | PASS |
| Memory/copy investigation | PASS |
| Quat overhead investigation | PASS |
| Scaling experiments | PASS |
| Ranked Class A roadmap | PASS |
| No unauthorized production opt | PASS |

**Verdict: PASS. GO for PERF-I1.**

---

## Concise technical summary

1. **Five most expensive ops:** (i) RANSAC hyp `Hi*P`/`inv`, (ii) batch visual `H*P`/`P*H.t*`/`inv`, (iii) ORB detectAndCompute, (iv) FLANN+assoc, (v) feature init (ORB-heavy).  
2. **Visual breakdown:** correct ~54%, match ~27%, init ~20%, delete &lt;1%.  
3. **Covariance correction:** already reuses `H_P` for `P` update; still pays extra `P*H.t` and dense zeros — kernel **7–12 ms** at N≈100.  
4. **Detect/match:** ~4.2 + ~2 ms of match stage; policy-bound.  
5. **Quat overhead:** ~0.2 ms A8 E vs Q; normalize/backup are `O(n²)` copies, not the visual dominant term.  
6. **Scaling:** strong in `n` and `M` for dense Kalman; A8 N range too narrow for in-flight fit.  
7. **Memory:** dense `H`, full `P` copies (normalize/backup), ORB buffers.  
8. **Existing opts:** static-landmark predict; once-per-frame `Rn2c`; `H_P` reuse in `P` update; env-gated profile.  
9. **Top opportunities:** PERF-A2, A3, A1, A4, A12, A6, A7, A9, A8, A5.  
10. **Benefits:** see §20; stack may cut several ms from `correct_ms` without policy change.  
11. **First slice:** **PERF-I1** visual matrix equivalence.  
12. **Regression:** baseline 47/47; no code change this slice.  
13. **Blockers:** `perf` denied; diag `comp_ms` empty.  
14. **GO/NO-GO:** **GO** for PERF-I1.
