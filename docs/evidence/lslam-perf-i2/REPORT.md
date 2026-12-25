# LSLAM-PERF-I2 — Single-threaded optimized BLAS/LAPACK backend evaluation

**Slice:** LSLAM-PERF-I2  
**Module:** LocalSLAM  
**Predecessors:** PERF-A1, I1a, I1b, I1c  
**Baseline:** `e3bfb347070d2e0b5b633cf799a9be4c544f7a24`  
**Implementation under test:** V2 (I1a hyp blocks + I1b structured batch Option B)  
**Date:** 2026-12-25  
**Verdict:** **PASS** (investigation) · **GO** for recommending single-threaded OpenBLAS (Option B)  
**Production dependency change:** none (OpenBLAS remains optional / isolated)  
**No commit / no push**

**Tables:** [`tables/`](tables/) · **Plots:** [`plots/`](plots/) · **Logs:** [`logs/`](logs/) · **Runtime:** `artifacts/experiments/lslam-perf-i2/` · **Isolated OpenBLAS:** `artifacts/tmp/lslam-perf-i2/openblas-prefix/`

---

## 1. Executive summary and verdict

Same V2 LocalSLAM binary was measured with reference netlib BLAS/LAPACK (**B0**) versus isolated OpenBLAS 0.3.26 pthread at **one** numerical thread (**B1**). Runtime maps verified the loaded backend for every operational run.

| Finding | Result |
|---------|--------|
| Kernel `P−KA` (N=100, M=47) | 5.08 → **0.29 ms** (~**17×**) |
| Kernel structured batch | 8.18 → **0.69 ms** (~**12×**) |
| QUAD visual `correct_ms` med | 4.65 → **1.15 ms** (~**4.05×**) |
| QUAD `total_ms` med | 14.84 → **10.95 ms** (~**1.36×**, −3.9 ms) |
| FW `correct_ms` med | 5.49 → **1.34 ms** (~**4.10×**) |
| Attitude correction med (QUAD) | 0.60 → **0.31 ms** (~**2×**) |
| Cumulative nonvisual ms (QUAD) | 6767 → **3547** (~**1.9×** less) |
| Numerical / RANSAC fixture equiv | **0 fails** |
| CTest | **49/49 PASS** on B0 and B1 |
| Multithread B2/B3 | Modest extra wall-clock on `P−KA`; little gain on full structured batch; **not recommended** by default |
| System BLAS alternatives | **unchanged** (still netlib) |

**Recommendation:** Option B — prefer single-threaded OpenBLAS for companion-computer deployment, selected at runtime/link without making it a mandatory production dependency.

**Next slice:** Class-A **prediction / attitude rollback backups and auxiliary selector structure** (PERF-A13/A14 family). ORB remains the largest visual cost but is policy-bound (Class C). Residual `P−KA` is no longer the top math bottleneck under OpenBLAS.

---

## 2. Initial repository and environment status

| Item | Value |
|------|-------|
| HEAD | `e3bfb34` + uncommitted V2 (I1a/I1b) + I2 stage profiling |
| V2 lib SHA256 | `1766ed9db6d17657…` (`artifacts/tmp/lslam-perf-i2/install`) |
| Compiler | g++ 13.3, `RelWithDebInfo` (`-O2 -g -DNDEBUG`) |
| Armadillo | 12.6.7 with `ARMA_DONT_USE_WRAPPER`, `ARMA_USE_BLAS`, `ARMA_USE_LAPACK` |
| OpenCV | 4.6.0; runs force `OPENCV_NUM_THREADS=1` |
| Default BLAS/LAPACK | Debian netlib via alternatives → `libblas.so.3.12.0` / `liblapack.so.3.12.0` |
| Host | Intel Core Ultra 9 275HX, 24 cores, x86_64, governor powersave |
| Method | Live Webots Earth oval (I1c harness); Plot2 disabled |

[`logs/env.txt`](logs/env.txt)

---

## 3. Current Armadillo / BLAS / LAPACK dependency audit

LocalSLAM CMake: `find_package(BLAS/LAPACK REQUIRED)` + compile defs above; links SONAMEs `libblas.so.3` / `liblapack.so.3` (not the Armadillo wrapper).

Runtime resolution is dynamic:

- **B0:** loader finds `/usr/lib/x86_64-linux-gnu/blas|lapack/…` (netlib).
- **B1:** `LD_LIBRARY_PATH` prepends extracted OpenBLAS pthread directory so the same SONAMEs resolve to OpenBLAS (and `libopenblas.so.0`).

OpenCV and ROS do not substitute the estimator BLAS in these runs. No permanent `update-alternatives` change was made.

---

## 4. OpenBLAS acquisition and isolated integration

- Downloaded Ubuntu packages with `apt-get download` (no privileged install): `libopenblas0-pthread` / `-dev` **0.3.26**.
- Extracted under `artifacts/tmp/lslam-perf-i2/openblas-prefix/`.
- Selection: `LD_LIBRARY_PATH=<…/openblas-pthread>` + `OPENBLAS_NUM_THREADS=1`.
- System alternatives verified before and after benches/ops: still netlib.

[`tables/backend_configuration.csv`](tables/backend_configuration.csv)

---

## 5–6. Verified runtime backends and threading

| Run | Declared | `/proc/.../maps` | `OPENBLAS_NUM_THREADS` |
|-----|----------|------------------|------------------------|
| QUAD-B0 | b0 | **netlib** | unset |
| QUAD-B1 | b1 | **OpenBLAS** | 1 |
| FW-B0 | b0 | **netlib** | unset |
| FW-B1 | b1 | **OpenBLAS** | 1 |

OpenBLAS probe: `OpenBLAS 0.3.26 NO_LAPACKE DYNAMIC_ARCH NO_AFFINITY Haswell MAX_THREADS=64`, `parallel=1` (pthread), `OPENBLAS_NUM_THREADS=1` → `openblas_get_num_threads()=1`.

**Note:** An initial B0 campaign inherited a polluted shell `LD_LIBRARY_PATH` from prior OpenBLAS tests; those runs were discarded (`*-contaminated`). Clean B0 re-runs with stripped paths are the reported baselines. `run_one.sh` now strips accidental OpenBLAS paths for B0.

[`tables/runtime_backend_verification.csv`](tables/runtime_backend_verification.csv) · [`tables/thread_verification.csv`](tables/thread_verification.csv)

---

## 7–10. Kernel benchmarks (B0 vs B1, optional B2/B3)

Identical V2 structured kernels; `ARMA_DONT_USE_WRAPPER`; interleaved dimensions `N∈{25…250}`, `M∈{10…80}`.

Production-representative **N=100, M=47** median ms:

| Kernel | B0 netlib | B1 OpenBLAS×1 | Speedup |
|--------|----------:|--------------:|--------:|
| `assemble_W` | 0.258 | 0.074 | 3.5× |
| `assemble_A` | 0.647 | 0.156 | 4.2× |
| `inv_S` | 0.264 | 0.053 | 4.9× |
| `P_minus_KA` | 5.081 | 0.293 | **17.4×** |
| `structured_batch_B` | 8.178 | 0.692 | **11.8×** |
| `aux_1row_correct` | 0.281 | 0.057 | 4.9× |
| `cov_copy` / `quat_norm` | (controls) | — | not meaningful (timer noise / not BLAS-bound) |

M=52 similar (~17× / ~11.6×).

**B2/B3 (informational only, N=100 M=47):**

| Kernel | ×1 | ×2 | ×4 |
|--------|---:|---:|---:|
| `P_minus_KA` | 0.293 | 0.184 | 0.149 |
| `structured_batch_B` | 0.692 | 0.591 | 0.622 |
| `inv_S` | 0.053 | 0.070 | 0.087 |

Extra threads help large GEMM somewhat but add little (or hurt) on the full structured batch / small inversions. **B1 remains the deployment candidate.**

[`tables/kernel_scaling.csv`](tables/kernel_scaling.csv) · plots: [`plots/kernel_P_minus_KA_N100.png`](plots/kernel_P_minus_KA_N100.png), [`plots/kernel_structured_batch_B_N100.png`](plots/kernel_structured_batch_B_N100.png), [`plots/kernel_Pka_scaling_N.png`](plots/kernel_Pka_scaling_N.png), [`plots/thread_scalability.png`](plots/thread_scalability.png)

---

## 11–12. Numerical and RANSAC decision equivalence

Deterministic fixture dumps under B0 vs B1: **70/70** matrix/vector arrays within justified tolerances (`tables/numerical_equivalence.csv`).

Hypothesis scoring / gate accept masks / best index / LI count / batch state: **55/55 PASS**, bit-identical on discrete decisions (`tables/ransac_decision_equivalence.csv`).

No threshold or policy changes. No bit-identical requirement on dense floats.

---

## 13. Nonvisual timing instrumentation

New optional `stage_profile.hpp` (`LSLAM_STAGE_PROFILE=1`, default off). Scoped timers around measurement-time prediction, attitude, altitude, external XY, speed, and range updates; flushed with visual profile.

| Run | Attitude med (ms) | Attitude Σ (ms) | Pred med (ms) | Pred Σ (ms) | Nonvisual Σ (ms) |
|-----|------------------:|----------------:|--------------:|------------:|-----------------:|
| QUAD-B0 | 0.599 | 5898 | 0.029 | 869 | **6767** |
| QUAD-B1 | 0.306 | 3033 | 0.016 | 515 | **3547** |
| FW-B0 | — | — | — | — | **1764** |
| FW-B1 | — | — | — | — | **903** |

OpenBLAS also reduces auxiliary / attitude covariance work (~2× attitude median on QUAD). Altitude/speed/range/XY stages were sparse or inactive under this mission config.

[`tables/nonvisual_timing_summary.csv`](tables/nonvisual_timing_summary.csv) · [`plots/nonvisual_demand.png`](plots/nonvisual_demand.png)

---

## 14–18. Operational campaign

I1c configuration: `earth_aerial.wbt`, earth-rectangle oval, slam-rigid, Mode 1, quaternion, LocalSLAM on, GlobalSLAM off, SLAM feedback off, Plot2 off, `OPENCV_NUM_THREADS=1`. Same V2 `.so` for all four runs; backend is the only intentional compute difference.

| Metric | QUAD-B0 | QUAD-B1 | FW-B0 | FW-B1 |
|--------|--------:|--------:|------:|------:|
| Verified backend | netlib | OpenBLAS | netlib | OpenBLAS |
| Numerical threads | 1 | 1 | 1 | 1 |
| Median active landmarks | 101 | 101 | 102 | 104 |
| Median accepted LI | 47 | 48 | 53 | 54 |
| `correct_ms` med / p95 | 4.65 / 7.17 | **1.15 / 1.62** | 5.49 / 7.37 | **1.34 / 1.71** |
| `total_ms` med / p95 | 14.84 / 18.48 | **10.95 / 12.32** | 15.89 / 20.03 | **11.67 / 12.95** |
| LI batch med | 4.60 | **1.10** | 5.44 | **1.29** |
| Match med | 6.06 | 6.00 | 6.03 | 5.99 |
| Init med | 4.13 | 3.75 | 4.52 | 4.14 |
| Peak RSS (kB, mission) | 512656 | 511152 | 369800 | 369760 |

Workload-matched: landmark and accepted-observation medians agree within live variability. Latency reduction tracks the backend, not a thinner map.

[`tables/operational_stage_comparison.csv`](tables/operational_stage_comparison.csv) · [`plots/operational_visual_latency.png`](plots/operational_visual_latency.png)

Mission-wrapper `/usr/bin/time` CPU (Webots-dominated) is nearly unchanged between backends; estimator-side savings appear in visual + stage profiles, not in total Webots wall CPU.

---

## 19–20. Estimation accuracy and robustness

| Run | XY RMSE (m) | Z RMSE (m) | 3D RMSE (m) | Endpoint 3D (m) | Mission |
|-----|------------:|-----------:|------------:|----------------:|---------|
| QUAD-B0 | 2.97 | 2.81 | 4.09 | 4.00 | complete |
| QUAD-B1 | 3.27 | 1.72 | 3.70 | 3.11 | complete |
| FW-B0 | 10.81 | 0.69 | 10.83 | 10.35 | complete |
| FW-B1 | 9.87 | 2.12 | 10.09 | 9.31 | complete |

QUAD XY differences are within prior live-sim scatter (I1c ~2.5–3.4 m). FW absolute XY remains the known historical limitation. No divergence, no unexplained discontinuities, no material decision-policy change in fixtures.

[`tables/operational_estimation_comparison.csv`](tables/operational_estimation_comparison.csv)

---

## 21. ARM64 / companion-computer implications

- Ubuntu/Debian ship `libopenblas0-pthread` for **arm64**; Raspberry Pi OS likewise.
- Same SONAME isolation (`LD_LIBRARY_PATH` or package alternatives) works without estimator source changes.
- Pi 5 (Cortex-A76): expect OpenBLAS NEON kernels; **do not** transfer desktop 12–17× ratios — re-measure on device.
- Prefer `OPENBLAS_NUM_THREADS=1` (and `OMP_NUM_THREADS=1`) to avoid contending with ROS/vision.
- Suggested Pi verification: maps check → thread probe → N=100/M=47 kernel bench → estimator replay or short flight log → latency + `top`/`perf` + thermal.

No Pi hardware was used in this slice.

---

## 22. Recommended numerical backend configuration

**Option B — single-threaded OpenBLAS**, optional.

Reproducible selection (experimental / deploy overlay):

```bash
export LD_LIBRARY_PATH=/path/to/openblas-pthread:$LD_LIBRARY_PATH
export OPENBLAS_NUM_THREADS=1 GOTO_NUM_THREADS=1 OMP_NUM_THREADS=1
# verify: openblas_get_num_threads==1 and /proc/<pid>/maps shows libopenblas
```

Do **not** make OpenBLAS mandatory in CMake for this slice. Keep Armadillo backend-agnostic (`ARMA_DONT_USE_WRAPPER` + system BLAS/LAPACK SONAMEs).

---

## 23. Updated bottleneck ranking (QUAD-B1)

| Rank | Operation | Approx med (ms) | Class |
|-----:|-----------|----------------:|-------|
| 1 | ORB match / detect-match | ~6.0 | C (policy) |
| 2 | Feature init ORB | ~3.8 | C |
| 3 | LI structured batch (post-OpenBLAS) | ~1.1 | A (optional further structure) |
| 4 | Attitude + prediction / aux | ~0.3 + cum. | A (rollback / selectors) |
| 5 | Quat normalize / full P copies | small | A (memory) |

[`tables/optimization_opportunities_updated.csv`](tables/optimization_opportunities_updated.csv) · [`plots/bottleneck_quad_b1.png`](plots/bottleneck_quad_b1.png)

**Recommended next slice:** surgical Class-A **prediction/attitude rollback block backups and auxiliary selector products** — not further hyp-kernel work, and not multithreaded BLAS.

---

## 24. Build and regression

| Backend | CTest |
|---------|-------|
| B0 netlib | **49/49 PASS** |
| B1 OpenBLAS×1 | **49/49 PASS** (same binaries, `LD_LIBRARY_PATH`) |

Quaternion remains default; Euler supported; I1a/I1b sources intact; profiling defaults off; NAM/VMT/GlobalSLAM untouched; system BLAS alternatives unchanged.

---

## 25–26. Acceptance / GO criteria

| Criterion | Status |
|-----------|--------|
| Backend identification | PASS |
| Isolated OpenBLAS | PASS |
| Runtime verification | PASS (clean B0 + B1) |
| Single-thread B1 | PASS |
| Kernel benches | PASS |
| Numerical / decision equiv | PASS |
| Operational B0/B1 both aircraft | PASS |
| Estimation regression | PASS (live variability only) |
| CTest both backends | PASS |
| No permanent system BLAS change | PASS |
| Meaningful compute benefit @ 1 thread | **GO** |
| No default multithread promotion | PASS |

---

## 27. Final technical summary

| Metric | QUAD-B0 | QUAD-B1 | FW-B0 | FW-B1 |
|--------|---------|---------|-------|-------|
| Verified backend | netlib | OpenBLAS 0.3.26 | netlib | OpenBLAS 0.3.26 |
| Numerical threads | 1 | 1 | 1 | 1 |
| Median active landmarks | 101 | 101 | 102 | 104 |
| Median accepted observations | 47 | 48 | 53 | 54 |
| Posterior `P−KA` kernel (N100/M47) | 5.08 ms | 0.29 ms | — | — |
| Visual correction med/p95 | 4.65 / 7.17 | 1.15 / 1.62 | 5.49 / 7.37 | 1.34 / 1.71 |
| Total visual med/p95 | 14.84 / 18.48 | 10.95 / 12.32 | 15.89 / 20.03 | 11.67 / 12.95 |
| Prediction med (meas-time) | 0.029 ms | 0.016 ms | (see tables) | (see tables) |
| Attitude correction med | 0.599 ms | 0.306 ms | (see tables) | (see tables) |
| Cumulative nonvisual Σ | 6767 ms | 3547 ms | 1764 ms | 903 ms |
| Mission process CPU (Webots wrap) | ~541 s | ~544 s | ~139 s | ~141 s |
| Peak RSS (kB) | 512656 | 511152 | 369800 | 369760 |
| XY RMSE (m) | 2.97 | 3.27 | 10.81 | 9.87 |
| 3D RMSE (m) | 4.09 | 3.70 | 10.83 | 10.09 |
| Mission completion | yes | yes | yes | yes |
| Numerical stability | OK | OK | OK | OK |

1. **Single-thread OpenBLAS kernel speedup:** ~12× structured batch, ~17× `P−KA` at production sizes.  
2. **Operational visual correction:** ~4.05× QUAD, ~4.10× FW.  
3. **Nonvisual:** ~1.9× lower cumulative stage time (QUAD).  
4. **Aggregate mission CPU:** dominated by Webots; estimator-side savings as above.  
5. **Thread verification:** `OPENBLAS_NUM_THREADS=1` → 1 worker; ROS/DDS threads unrelated.  
6. **Multithread trade-off:** small desktop wall-clock gain on large GEMM; poor efficiency / possible regression on batch/inv — keep single-thread default.  
7. **Equivalence:** fixtures PASS; live RMSE within variability.  
8. **ARM64:** package + env isolation practical; re-bench on Pi 5.  
9. **Top remaining costs:** ORB match, init ORB, residual LI batch, attitude/prediction, memory copies.  
10. **Recommended backend:** single-threaded OpenBLAS (optional).  
11. **Next slice:** prediction/attitude rollback + aux selectors.  
12. **Regression:** 49/49 × 2 backends.  
13. **Blockers:** none for recommendation; Pi measurements still required before claiming embedded gains.  
14. **GO/NO-GO:** **GO** for recommending single-threaded OpenBLAS.

---

## 28. Exact files created or modified

**Production / LocalSLAM (behavior-neutral profiling only for I2):**

- `src/localslam/src/stage_profile.hpp` (new, default off)
- `src/localslam/src/ekf.cpp` (stage timers)
- `src/localslam/src/localslam_component.cpp` (flush + include)
- Prior uncommitted V2: hyp/batch blocks, visual profile, CMake, tests (I1a/I1b)

**Evidence (this slice):** `docs/evidence/lslam-perf-i2/**` scripts, tables, plots, logs.

**Artifacts (gitignored runtime):** `artifacts/tmp/lslam-perf-i2/`, `artifacts/experiments/lslam-perf-i2/`.

---

## 29. Remaining limitations

- Live sims → run-to-run estimation scatter; not identical-sensor replay.
- `/usr/bin/time` measures Webots mission wrapper, not LocalSLAM alone.
- Desktop OpenBLAS (Haswell DYNAMIC_ARCH) ≠ Pi 5 performance.
- First B0 attempt contaminated by shell `LD_LIBRARY_PATH`; superseded by verified clean re-runs.
- OpenBLAS not promoted to a required CMake dependency (intentional).
