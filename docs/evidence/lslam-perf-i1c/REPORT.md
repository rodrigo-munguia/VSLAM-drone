# LSLAM-PERF-I1c — Consolidated operational verification and bottleneck reassessment

**Slice:** LSLAM-PERF-I1c  
**Module:** LocalSLAM  
**Predecessors:** PERF-A1, I1a, I1b  
**Baseline:** `e3bfb347070d2e0b5b633cf799a9be4c544f7a24`  
**Date:** 2026-12-25  
**Verdict:** **PASS**  
**Production optimizations:** none (verification only)  
**No commit / no push**

**Tables:** [`tables/`](tables/) · **Plots:** [`plots/`](plots/) · **Logs:** [`logs/`](logs/) · **Runtime:** `artifacts/experiments/lslam-perf-i1c/`

---

## 1. Executive summary and verdict

Five matched live Earth-oval experiments (Plot2 disabled) measured V0 / V1 / V2 on quaternion LocalSLAM:

| Finding | Result |
|---------|--------|
| **I1a (hyp matrix)** | 0.301 → 0.024 ms (~12.6×) but **median RANSAC hyps = 1** → **~0%** change in `correct_ms` (11.76 → 11.72) |
| **I1b (batch)** | `correct_ms` 11.72 → **4.76** (~**2.46×**); LI batch 11.62 → 4.70 |
| **Combined QUAD** | `correct_ms` **2.47×**; `total_ms` 21.95 → **15.39** (~**1.43×**, −6.6 ms) |
| **Combined FW** | `correct_ms` 13.29 → **5.39** (~**2.47×**); `total_ms` 23.80 → **15.83** |
| **Estimation** | All missions completed; QUAD XY RMSE 2.5–3.4 m (live variability); FW large XY retained as known limitation |
| **CTest** | **49/49 PASS** on V2 |

**New V2 bottleneck ranking:** ORB detect/match ≈ init ORB ≈ residual LI batch (`P−KA`) dominate; I1a hyp kernel is operationally negligible under adaptive 1-Point RANSAC.

**Next slice (GO):** Class-A **auxiliary selector / predict-rollback** (PERF-A13/A14) *or* further residual batch `P−KA` structure — not more hyp-kernel work. ORB remains large but policy-bound (Class C).

---

## 2. Initial repository and build status

| Item | Value |
|------|-------|
| HEAD | `e3bfb34` + uncommitted I1a/I1b/I1c instrumentation |
| Compiler | g++ 13.3 RelWithDebInfo |
| Armadillo / OpenCV | 12.6.7 / 4.6.0 |
| BLAS | netlib reference |
| OpenCV threads | host default 24; runs set `OPENCV_NUM_THREADS=1` |
| Method | Live Webots (A8 harness); replay not used (same rationale as A8) |

[`logs/env.txt`](logs/env.txt)

---

## 3. Verified V0 / V1 / V2 identities

| Variant | Content | `liblocalslam_component.so` SHA256 (prefix) |
|---------|---------|-----------------------------------------------|
| V0 | `e3bfb34` dense hyp+batch + equivalent profile timers | `4795bb9876dd…` |
| V1 | I1a block hyp; dense batch; profile timers | `fe15a128df04…` |
| V2 | I1a + I1b structured batch + rescue `Si` | `f3807b9922ee…` |

Source sets: `artifacts/tmp/lslam-perf-i1c/srcsets/{v0,v1,v2}/`  
Installs: `artifacts/tmp/lslam-perf-i1c/install-{v0,v1,v2}/`  
Apply helper: [`scripts/apply_variant.sh`](scripts/apply_variant.sh)

Working tree restored to **V2** after campaign.

---

## 4–6. Experimental configuration and methodology

- World / mission / payload / sensors: identical to A8 (`earth_aerial.wbt`, `earth-rectangle`, `slam-rigid`, Mode 1, quaternion).
- Quad: `tangent-5` 5 m/s; FW: `fw-forward` 15 m/s.
- Plot2 **disabled** ([`scripts/observe_i1c.py`](scripts/observe_i1c.py)); camera still requires `--render`.
- Equivalent `LSLAM_VISUAL_PROFILE` schema across variants (hyp + LI/HI/rescue fields).
- Five runs: QUAD-V0/V1/V2, FW-V0/V2 ([`tables/experiment_manifest.csv`](tables/experiment_manifest.csv)).

---

## 7. Profiling instrumentation and overhead

Extended `visual_profile.hpp` (env-gated): `ransac_hyp_*`, `li_batch_ms`, `rescue_ms`, `hi_batch_ms`, `n_li`, `n_hi`.  
Timers wrap existing calls only — no estimator math changes.  
Hyp-matrix timer overhead is small vs V0 dense cost; with V2 hyp_mat≈0.01 ms, timer granularity may be comparable (still useful comparatively).

Nonvisual: `dynamic_diag` present but `comp_ms` remains largely unset (known PERF-A1 gap) — [`tables/nonvisual_timing_summary.csv`](tables/nonvisual_timing_summary.csv).

---

## 8–12. Operational results (steady mapping, `n_feats≥50`, accepted corrections)

Full table: [`tables/operational_stage_comparison.csv`](tables/operational_stage_comparison.csv) · plots under [`plots/`](plots/).

### Consolidated comparison

| Metric | QUAD-V0 | QUAD-V1 | QUAD-V2 | FW-V0 | FW-V2 |
|--------|--------:|--------:|--------:|------:|------:|
| Mission completion | yes | yes | yes | yes | yes |
| Active landmarks, median | 101 | 101 | 102 | 103 | 102 |
| RANSAC hyps, median (p95) | 1 (2) | 1 (2) | 1 (2) | 1 | 1 |
| Accepted LI obs, median | 47 | 47 | 47 | 52 | 52 |
| Hyp matrix latency med (ms) | 0.301 | 0.024 | 0.012 | 0.306 | 0.007 |
| Complete hyp latency med (ms) | ~0.33 | ~0.04 | ~0.039 | — | — |
| LI batch med (ms) | 11.34 | 11.62 | **4.70** | 12.88 | **5.35** |
| Visual correction med/p95 (ms) | 11.76 / 16.6 | 11.72 / 16.8 | **4.76 / 7.4** | 13.29 / 17.6 | **5.39 / 7.4** |
| Total visual med/p95 (ms) | 21.95 / — | 22.05 / — | **15.39 / —** | 23.80 / — | **15.83 / —** |
| XY RMSE (m) | 2.51 | 3.26 | 3.39 | 12.07 | 10.29 |
| 3D RMSE (m) | 2.92 | 3.64 | 3.68 | 12.12 | 10.48 |
| Attitude RMSE | n/a (not in events) | n/a | n/a | n/a | n/a |
| Numerical stability | finite / completed | same | same | same | same |

Workload-normalized by landmark bin: [`tables/workload_normalized_latency.csv`](tables/workload_normalized_latency.csv) — I1b LI/correct reductions persist at matched N≈100.

---

## 13. Measured I1a operational improvement

QUAD-V0 → V1:

- Hyp matrix: **0.301 → 0.024 ms (~12.6×)** — confirms production I1a kernel.
- Adaptive RANSAC: **median 1 hypothesis** (p95=2, max=3) → absolute save ≈ **0.28 ms/frame**.
- `correct_ms`: **11.76 → 11.72 (~1.003×)** — **no meaningful end-to-end correction speedup**.

Isolated 87× hyp kernel does **not** imply RANSAC or visual speedup when hyp count collapses.

---

## 14. Measured I1b incremental improvement

QUAD-V1 → V2:

- LI batch: **11.62 → 4.70 ms (~2.47×)**
- `correct_ms`: **11.72 → 4.76 (~2.46×)**
- HI rescue/batch: negligible in this workload (`n_hi`≈0, rescue ≪1 ms)

Dense batch elimination is the dominant realized production win.

---

## 15. Combined visual processing improvement

| Aircraft | correct med | speedup | total med | Δ total |
|----------|------------:|--------:|----------:|--------:|
| QUAD V0→V2 | 11.76→4.76 | **2.47×** | 21.95→15.39 | **−6.56 ms** |
| FW V0→V2 | 13.29→5.39 | **2.47×** | 23.80→15.83 | **−7.97 ms** |

---

## 16. Nonvisual estimator computational profile

Incomplete: `dynamic_diag.comp_ms` not populated. Nonvisual ranking still relies on A1 source audit + this gap. Recommended to instrument prediction/aux in a follow-on measurement slice before claiming nonvisual dominance.

---

## 17. Workload-normalized comparison

Similar N≈100–103 and n_li≈47–52 across QUAD variants → latency deltas are computational, not workload artifacts. Hyp counts also matched (median 1).

---

## 18–19. Estimation accuracy and numerical stability

[`tables/operational_estimation_comparison.csv`](tables/operational_estimation_comparison.csv)

- All five runs reached `mission_done`.
- QUAD XY/3D RMSE vary ~2.5–3.7 m across live runs — consistent with A8 live non-repeatability; **no evidence of estimator divergence**.
- FW absolute XY remains large (known limitation); V2 not worse than V0.
- No NaN crashes; quaternion mode loaded (`quaternion_ready=1`) in all component logs.

---

## 20. Updated V2 computational bottleneck ranking

QUAD-V2 median stage contributions (approx.):

| Rank | Stage | Median ms | Notes |
|-----:|-------|----------:|-------|
| 1 | Match (ORB+FLANN+project) | 6.07 | detect_match ≈ 4.06 |
| 2 | LI batch correction | 4.70 | residual dense `P−KA` / inv |
| 3 | Init (incl. ORB) | 4.31 | detect_init ≈ 3.63 |
| 4 | RANSAC hyp (all) | 0.039 | matrix ≈ 0.012 |
| 5 | Delete | 0.11 | |
| — | Rescue / HI batch | ≪0.01 | rare HI |

**vs PERF-A1:** hyp `Hi*P` and dense batch assembly are no longer top correction costs; **ORB + residual LI covariance update** now lead. A1’s ~54% “correct” share dropped from ~12 ms to ~4.8 ms.

---

## 21. Updated optimization opportunity matrix

[`tables/optimization_opportunities_updated.csv`](tables/optimization_opportunities_updated.csv)

Priority order after I1c:

1. Residual dense posterior update in visual batch (still ~4.7 ms)  
2. ORB detect cost (large; Class C / reuse audit only)  
3. Aux selector dense `H*P` (PERF-A13) — needs timed measurement  
4. Predict/attitude rollback copies (PERF-A14)  
5. Quaternion covariance normalization (measure first)  
6. BLAS backend (deployment)  
7. Hyp reprojection (low — hyps≈1)

---

## 22. Recommended next implementation slice

**GO: PERF-A13 (aux measurement block/selector products) and/or PERF-A14 (rollback block backups)** after adding the missing nonvisual timers *or* a focused residual-batch `P−KA` Class-A study if visual-only CPU remains the target.

Do **not** prioritize further RANSAC hypothesis matrix work — operationally saturated.

Do **not** change ORB policy without a dedicated Class-C decision.

---

## 23. Build and regression results

V2 default install + `ctest` → **49/49 PASS** ([`logs/ctest_full.txt`](logs/ctest_full.txt)).  
Quaternion default; Euler supported; I1a/I1b intact; NAM/VMT/GlobalSLAM untouched.

---

## 24. Exact files created or modified

**Instrumentation (behavior-neutral):** `visual_profile.hpp`, `ekf_visual_update_With_validation.cpp` (LI/HI/rescue timers)  
**Harness:** `docs/evidence/lslam-perf-i1c/scripts/{run_one,observe_i1c,apply_variant}.*`  
**Evidence:** this report + `tables/` + `plots/` + `logs/`  
**Runtime:** `artifacts/experiments/lslam-perf-i1c/{QUAD,FW}-V*`  
**Variant artifacts:** `artifacts/tmp/lslam-perf-i1c/{srcsets,install-*,build-*}/`

---

## 25. Remaining limitations

- Live sims ≠ identical sensor streams (estimation RMSE noise).  
- Attitude RMSE not in event stream.  
- Nonvisual stage timing still incomplete.  
- FW oval wall time shorter (faster airspeed) → fewer visual frames.  
- Timer overhead on sub-0.05 ms stages.

---

## Final technical summary

1. **I1a operational speedup:** hyp matrix ~12.6×; **correct/total ~1.00×** (hyps median 1).  
2. **I1b incremental:** correct **~2.46×**; LI **~2.47×**.  
3. **Combined visual:** QUAD/FW correct **~2.47×**; total visual **~1.43× / ~1.50×**.  
4. **Top remaining:** ORB match, residual LI `P−KA`, ORB init.  
5. **Quat norm / rollback:** not quantified live — still open Class A.  
6. **Priority order:** residual batch / aux-A13 / rollback-A14 / measure quat-norm / BLAS / ORB policy.  
7. **Next slice:** **GO PERF-A13 and/or A14** (or residual batch GEMM), not hyp.  
8. **Regression:** **49/49 PASS**.  
9. **Blockers:** none for next Class-A slice; nonvisual timers recommended.  
10. **GO/NO-GO:** **GO** for next optimization; **STOP** further hyp-kernel investment.
