# LSLAM-PERF-I3a — Quaternion covariance normalization and prediction rollback copy optimization

**Verdict: PASS / GO**
**Optimization class:** A (mathematically equivalent block structure)
**Date:** 2026-12-25
**Baseline HEAD / I2-CLOSE:** `fde7fde8615362c1cf50790115cb28bdbca9f34b`
**Working tree:** I3a source + evidence; unstaged I2-CLOSE REPORT expansion preserved; **no commit/push**.

---

## 1. Executive summary

Two Class-A copy reductions were audited, measured, implemented, and verified:

| Optimization | Decision | Evidence |
|---|---|---|
| Quaternion normalization: avoid full `P` copy; transform `Pqq/Pqs/Psq` only | **ACCEPT** | Dense `T P Tᵀ` equivalence; failure atomicity; kernel ~8.5× at N=100 |
| Prediction rollback: back up robot + `Prr/Prm/Pmr` + `Pc` (not full `x,P`) | **ACCEPT** | Write-set verified in production; multi-substep atomicity; kernel ~90× at N=100 |
| Attitude/aux **correction** full-`P` rollback | **out of scope** (correct: those updates rewrite full `P`) | — |
| Drop/`weaken` `P.is_finite` in normalize | **REJECT** | Preserved; remains O(n²) validation floor |

Operational C1 smoke (OpenBLAS×1, earth oval, quaternion) completed with OpenBLAS confirmed in process maps. Deterministic numerical/atomicity suites **51/51 PASS** under OpenBLAS and netlib. Live RMSE shows run-to-run Z variation vs historical I2; XY comparable; correctness rests on deterministic tests.

---

## 2. Repository and validated baseline

| Item | Value |
|---|---|
| Git HEAD | `fde7fde` (= I2-CLOSE closure commit) |
| I2-CLOSE present | Yes (`docs/evidence/lslam-perf-i2-close/`, BLAS tooling) |
| Build | `colcon` Release, `CMAKE_CXX_FLAGS_RELEASE=-O3 -DNDEBUG` |
| Primary backend | `LSLAM_BLAS_BACKEND=openblas` → `deps/openblas-pthread`, `OPENBLAS_NUM_THREADS=1` |
| Compatibility backend | `LSLAM_BLAS_BACKEND=system` (netlib) |
| Pre-I3a kernels | Retained in `scripts/copy_kernel_bench.cpp` (`baseline_*` impls) |

---

## 3. Covariance-copy inventory

See `tables/copy_inventory.csv`.

**In scope (this slice)**

1. `normalize_quaternion_state_covariance` — pre: `arma::mat P_new = P` full copy; post: 4×4 + cross temps; `Pss` untouched. Full `P.is_finite()` retained.
2. Measurement-time / prediction-only rollback — pre: full `x` + full `P` + `Pc`; post: `x[0:12]`, `Prr`, `Prm`, `Pmr`, `Pc`. Single snapshot per propagation interval (not per substep).

**Out of scope**

- Enclosing attitude / auxiliary / visual correction transactions (may rewrite entire `P`).
- Prediction arithmetic itself (already block-structured since OPT-A1 / QUAT-A3).

---

## 4. Pre-optimization timing (OpenBLAS×1)

Kernel bench: `scripts/copy_kernel_bench.cpp` → `tables/kernel_latency_scaling.csv`.

Selected medians (ms):

| N | dim | Norm baseline | Norm optimized | Backup baseline | Backup optimized |
|---:|---:|---:|---:|---:|---:|
| 0 | 13 | 0.0014 | 0.0016 | 0.00021 | 0.00032 |
| 50 | 163 | 0.204 | 0.024 | 0.159 | 0.0032 |
| 100 | 313 | 0.707 | 0.083 | 0.530 | 0.0059 |
| 250 | 763 | 5.71 | 0.520 | 4.12 | 0.027 |

At N=0 both backups move the same byte volume (robot-only state); optimized path is not faster. Benefit appears as soon as landmarks exist — matching the UAV companion map regime.

`P.is_finite` alone at N=100 ≈ 0.066 ms (≈80% of optimized norm latency) — validation remains a quadratic floor.

Netlib-focused repeat: `tables/kernel_latency_scaling_netlib.csv` (same qualitative scaling; copy wins are not OpenBLAS-specific).

---

## 5. Prediction write-set analysis

See `tables/prediction_write_set.csv`.

Production `prediction_euler_noise_driven` / `prediction_quat_nav_to_body_noise_driven`:

- Update `x[0:12]` only.
- Update `P(0:12,0:12)`, `P(0:12,13:)`, `P(13:,0:12)` only.
- Leave landmark means and `Pmm` untouched (verified by test).
- Optionally update `Pc` via `prediction_compute_CL_cov`.

`state_time_` is committed **only after** successful propagation at the caller — failure paths do not advance the authoritative timestamp.

---

## 6–8. Mathematics and implementation

### Normalization

Unchanged: `q' = q/‖q‖`, `Jn = (I − q'q'ᵀ)/‖q‖`.

Partition update (independent cross-blocks; no new symmetry assumption):

```
Pqq' = Jn Pqq Jnᵀ
Pqs' = Jn Pqs
Psq' = Psq Jnᵀ
Pss' = Pss
```

Pre-I3a used `Psq' := (Jn Pqs)ᵀ`. For symmetric priors this matches; asymmetric priors now match the dense `blkdiag(Jn,I)` reference.

Commit only after Jacobian/normalize succeed; temps avoid aliasing; `Pss` never rewritten.

### Prediction rollback

Helpers in `ekf.cpp` (file-local): `capture_prediction_rollback` / `restore_prediction_rollback`.

Wired into:

- `run_measurement_time_prediction`
- `propagate_authoritative_state_to_time`

Optional profile stages (disabled by default): `prediction_backup`, `prediction_restore`.

Test hook: `EKF::test_set_fail_prediction_after_substeps(n)`.

---

## 9. Preserved validation semantics

- Full `x.is_finite()` and `P.is_finite()` before normalize — **retained**.
- Near-zero / nonfinite quaternion rejection — **retained**.
- Nonfinite entries in untouched `Pss` still reject normalization — **verified**.
- No Joseph form, no symmetrization, no regularization, no noise/Jacobian/model changes.

---

## 10–15. Equivalence, atomicity, integration

New target: `test_perf_i3a_copy_opt` (9 tests) — all PASS.

| Suite | Result |
|---|---|
| Norm vs dense `T P Tᵀ` (N∈{0,3,25,80}, multi-seed) | PASS |
| Norm vs legacy full-copy on symmetric PSD | PASS |
| `Pss` exact bit preservation | PASS |
| Asymmetric cross-blocks vs dense | PASS |
| Sign / repeated normalize | PASS |
| Failure atomicity (zero-q, NaN-q, Inf in Pss, dim mismatch) | PASS |
| Prediction leaves landmarks/`Pmm` exact | PASS (Euler+quat) |
| Fail before first / after 2 of 5 substeps; timestamp unchanged | PASS |
| Post-failure subsequent predict ≡ clean estimator | PASS |
| Successful path ≡ direct substeps | PASS |
| Attitude correction still unit-normalizes at boundary | PASS |

Supporting CSVs: `tables/numerical_equivalence.csv`, `tables/failure_atomicity.csv`.

---

## 16–17. Memory / kernel scaling

`tables/copy_volume_scaling.csv`, `tables/kernel_latency_scaling.csv`.

At N=100 (dim 313):

| Op | Bytes baseline → optimized | Med latency |
|---|---|---|
| Norm temps/copy | 783752 → 19904 (~39×) | 0.707 → 0.083 ms (~8.5×) |
| Pred backup | 786288 → 63888 (~12×) | 0.530 → 0.0059 ms (~90×) |

Optimized norm latency is **not** fully linear: `P.is_finite` still scans O(n²).

---

## 18–19. Operational verification (C0 vs C1)

- **C0:** I2 QUAD-B1 historical OpenBLAS×1 oval (`docs/evidence/lslam-perf-i2`).
- **C1:** `artifacts/experiments/lslam-perf-i3a/C1-QUAD` — same mission/profile/env; quaternion; GlobalSLAM off; Plot2 off; OpenBLAS×1 verified in `/proc/*/maps`.

**Stages** (`tables/operational_stage_comparison.csv`):

| Stage | C0 med (ms) | C1 med (ms) | Notes |
|---|---:|---:|---|
| prediction_meas_time | 0.0162 | 0.0175 | Arithmetic only (Scoped inside propagate) |
| prediction_backup | *(unprofiled; full P)* | 0.0039 | Now O(n); was O(n²) outside timer |
| attitude | 0.306 | 0.352 | Live variance; normalize is a fraction of stage |
| visual correct (steady) | ~1.15 (I2 table) | 1.30 | Live variance |
| visual total (steady) | ~10.95 (I2) | 13.05 | Live variance |

C1 median `x_len` during prediction ≈ **319** (≈102 landmarks) — regime where kernel predicts large copy wins.

**Estimation** (`tables/operational_estimation_comparison.csv`):

| | C0 I2 QUAD-B1 | C1 I3a |
|---|---:|---:|
| XY RMSE (m) | 3.27 | 3.19 |
| Z RMSE (m) | 1.72 | 3.12 |
| 3D RMSE (m) | 3.70 | 4.46 |
| Endpoint 3D (m) | 3.11 | 4.19 |
| n_matched | 12251 | 12274 |
| Mission complete | True | True |

Independent live sims; Z/endpoint differ within historical campaign scatter. No deterministic regression. Primary correctness: equivalence/atomicity tests.

---

## 20. Regression

| Backend | CTest targets | Result |
|---|---|---|
| OpenBLAS×1 | 51/51 | PASS |
| system/netlib | 51/51 (384 gtest cases) | PASS |

Quaternion remains default; Euler supported; profiling disabled by default; NAM/VMT/GlobalSLAM untouched.

---

## 21. Benefit vs complexity

| Item | Latency | Copy volume | Complexity | Failure impact | Decision |
|---|---|---|---|---|---|
| Norm block transform | Large for N≳25 | O(n²)→O(n) temps | Low (subviews + temps) | Unchanged contract | **ACCEPT** |
| Pred write-set backup | Large for N≳25 | O(n²)→O(n) | Low (local helpers, 2 call sites) | Interval atomicity preserved | **ACCEPT** |
| Skip `P.is_finite` | Would remove O(n²) floor | — | — | Weakens validation | **REJECT** |
| Attitude correction robot-only backup | — | — | Unsafe without write-set | — | **not implemented** |

---

## 22. Remaining opportunities (next slice)

Recommended **one** focused follow-on:

**PERF-I3b — Auxiliary measurement selector / Jacobian products** (altitude, speed, range, external XY), with isolated microbenchmarks under OpenBLAS×1.

Do **not** apply robot-only rollback to attitude/visual corrections without proving those paths leave landmark blocks unchanged (they do not).

Secondary (lower priority): optional faster finite-checks that preserve rejection semantics; ORB Class-C; Pi 5 on-device confirm.

---

## 23. Files created or modified

**Production**

- `src/localslam/src/ekf_quat_attitude.cpp` — block normalize
- `src/localslam/src/ekf.cpp` — write-set backup/restore + profile notes + fail hook site
- `src/localslam/src/ekf.hpp` — `test_set_fail_prediction_after_substeps`
- `src/localslam/CMakeLists.txt` — `test_perf_i3a_copy_opt`
- `src/localslam/test/test_perf_i3a_copy_opt.cpp` — new
- `docs/design/localslam-computational-performance.md` — roadmap update

**Evidence**

- `docs/evidence/lslam-perf-i3a/REPORT.md` (this file)
- `docs/evidence/lslam-perf-i3a/scripts/{copy_kernel_bench.cpp,smoke_quad_c1.sh}`
- `docs/evidence/lslam-perf-i3a/tables/*.csv`
- `docs/evidence/lslam-perf-i3a/logs/*`
- Runtime: `artifacts/experiments/lslam-perf-i3a/C1-QUAD/` (untracked)

---

## 24. Acceptance checklist

- [x] Copy inventory before change
- [x] Write-set from production source
- [x] Math preserved; unchanged blocks exact
- [x] Validation semantics preserved
- [x] Quaternion constraints
- [x] Interval rollback atomicity + timestamps
- [x] Measurable copy/latency benefit (retained opts)
- [x] Focused ops C1 completed (OpenBLAS verified)
- [x] No material unexplained **deterministic** regression
- [x] Dual-backend 51/51
- [x] No unauthorized estimator/backend policy changes
- [x] No commit/push

---

## 25. Final technical summary

| Metric | I2-CLOSE baseline | I3a |
|---|---|---|
| Normalization covariance bytes copied (N=100) | 783752 | 19904 temps |
| Normalization median/p95 (N=100, ms) | 0.707 / 0.779 | 0.083 / 0.090 |
| Prediction backup bytes (N=100) | 786288 | 63888 |
| Prediction backup median/p95 (N=100, ms) | 0.530 / 0.575 | 0.0059 / 0.0060 |
| Complete prediction median/p95 (ops, ms) | 0.016 / 0.019 (arith only) | 0.0175 / 0.023 (+ backup 0.0039) |
| Cumulative normalization | *(inside attitude/visual)* | *(same call sites)* |
| Cumulative prediction processing (ops sum) | ~515 ms arith | ~652 ms arith + 157 ms backup profiled |
| Attitude correction median (ops) | 0.306 ms | 0.352 ms (live) |
| Visual correction median (ops) | ~1.15 ms | 1.30 ms (live) |
| Total visual processing median | ~10.95 ms | 13.05 ms (live) |
| XY RMSE | 3.27 m | 3.19 m |
| Numerical equivalence | — | PASS |
| Failure atomicity | — | PASS |

1. **Inefficiencies:** full `P` copy in normalize; full `x,P` prediction rollback despite static landmarks.
2. **Norm opt:** ACCEPT.
3. **Pred rollback opt:** ACCEPT.
4. **Omitted:** weakening `P.is_finite`; attitude-correction rollback.
5. **Equivalence:** PASS (dense + legacy-symmetric + prediction).
6. **Atomicity:** PASS (norm + multi-substep pred).
7. **Copy scaling:** quadratic → linear temps/backups; validation scan still quadratic.
8. **Isolated compute:** large wins for N≳25 (see kernel table).
9. **Operational:** backup now cheap at x_len≈319; stage medians within live noise vs I2.
10. **Estimation:** XY stable; Z/endpoint live variability vs historical C0.
11. **Regression:** 51/51 OpenBLAS and netlib.
12. **Files:** listed in §23.
13. **Blockers:** none for merge of this slice (await user review/commit).
14. **Next slice:** auxiliary measurement selector products (I3b).
15. **GO/NO-GO:** **GO**.
