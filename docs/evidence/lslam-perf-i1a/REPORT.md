# LSLAM-PERF-I1a — Block-wise 1-Point RANSAC hypothesis computation

**Slice:** LSLAM-PERF-I1a  
**Module:** LocalSLAM  
**Predecessor:** LSLAM-PERF-A1 (PASS)  
**Validated baseline:** `e3bfb347070d2e0b5b633cf799a9be4c544f7a24`  
**Date:** 2026-12-25  
**Verdict:** **PASS**  
**Recommendation:** **GO** for PERF-I1b (structured batch visual correction)

**No commit / no push.** Batch visual EKF mathematics, RANSAC policies, noise, and Jacobians unchanged.

**Tables:** [`tables/`](tables/) · **Plots:** [`plots/`](plots/) · **Scripts:** [`scripts/`](scripts/) · **Logs:** [`logs/`](logs/)

---

## 1. Executive summary and verdict

Replaced dense `Hi(2×n)·P` products inside `Visual_update_One_Point_ransac_hypotheses_e` with a mathematically equivalent block-wise gain intermediate:

\[
W = P_{[:,0:12]} H_r^\top + P_{[:,j:j+2]} H_m^\top,\quad
S = H_r W_{[0:12,:]} + H_m W_{[j:j+2,:]} + R,\quad
K = W\,S^{-1}
\]

Anchors use the robot-only form (no landmark block), matching existing `FeatPrediction` structure.

| Evidence | Result |
|----------|--------|
| Numerical kernel vs dense | max \|ΔK\|, \|ΔS\|, \|ΔW\| ≪ 5×10⁻⁹ (bench often ~10⁻¹⁵) |
| RANSAC inlier decisions (fixed hyp sequence) | identical support / inlier sets |
| Isolated kernel @ N=100, 30 hyps | **87.6×** (6.775 → 0.077 ms) |
| Fixture hyp-loop @ N=100, 30 hyps | **78.7×** loop (proxy classification) |
| LocalSLAM CTest | **48/48 PASS** (was 47 + new `test_perf_i1a_hyp_block`) |
| Batch visual path | **unchanged** |

Estimated A8 QUAD-Q impact (N≈101, ~30 adaptive hyps): hyp-matrix save ≈ **6.7 ms/frame** → `correct_ms` 12.3 → ~5.6 ms; `total_ms` 22.7 → ~16.0 ms. Live matched before/after Webots was not re-run in this slice (see §19).

---

## 2. Initial repository and build status

| Item | Value |
|------|-------|
| HEAD | `e3bfb34` (quaternion default baseline) |
| Working tree (pre-slice) | clean on `main` |
| Build | `colcon` / `CMAKE_BUILD_TYPE=RelWithDebInfo` |
| Compiler | g++ 13.3.0 `-O2` (RelWithDebInfo) + Armadillo BLAS/LAPACK defs |
| Armadillo | 12.6.7 |
| OpenCV | 4.6.0 (`getNumThreads()=24` on host; production YAML often 1) |
| BLAS | netlib reference `libblas.so.3.12.0` (no OpenBLAS) |
| CPU | Intel Core Ultra 9 275HX, 24 cores, AVX2 |
| Pre-change RANSAC/visual tests | PASS |

See [`logs/env.txt`](logs/env.txt).

---

## 3. Original RANSAC hypothesis computation

Production path (`ekf_visual_update_With_validation.cpp::Visual_update_One_Point_ransac_hypotheses_e`):

1. Adaptive loop (initial `n_hyp=100`, `p=0.99`).
2. `select_random_match` → feature or **anchor**.
3. `FeatPrediction` → dense `Hi(2×n)`, `hi`, `zi`, `Ri`.
4. `H_P = Hi*P`; `Si = H_P*Hi.t()+Ri`; `K = P*Hi.t()*inv(Si)`.
5. `xi = x + K*(zi-hi)` — **state only**; prior `P` untouched.
6. `Find_matches_below_a_treshold` on `xi` (reprojections).
7. Update best inliers / adaptive `n_hyp`.

Confirmed: hypothesis generation does not update estimator covariance.

---

## 4. Mathematical derivation of block-wise computation

For an XYZ landmark observation, `Hi` has nonzero blocks `Hr` (2×13) and `Hm` (2×3) at landmark index `j`. Then:

\[
W := P H_i^\top = P_{[:,0:12]} H_r^\top + P_{[:,j:j+2]} H_m^\top
\]

(valid without assuming `P` symmetry). Innovation covariance:

\[
S = H_i W + R = H_r W_{[0:12,:]} + H_m W_{[j:j+2,:]} + R
\]

Gain: `K = W * inv(S)` with the same `arma::inv` as production.

Floating-point evaluation order differs from `(Hi*P)*Hi.t()`; equivalence is numerical, not bit-identical.

Anchors: `Hi` is robot-only → omit `Hm` terms (production already leaves landmark columns zero).

---

## 5. Exact implementation changes

| File | Change |
|------|--------|
| `src/localslam/src/ekf_visual_hyp_block.{hpp,cpp}` | **New** helpers `single_obs_hyp_gain_block` / `_dense` |
| `ekf_visual_update_With_validation.cpp` | `FeatPrediction_blocks`; hyp loop uses block gain; dense `FeatPrediction` retained for rescue/tests |
| `visual_profile.hpp` | Optional TLS: `ransac_hyp_ms`, `ransac_hyp_matrix_ms`, `ransac_hyps` (env-gated) |
| `CMakeLists.txt` | Compile hyp_block; add `test_perf_i1a_hyp_block` |
| `test/test_perf_i1a_hyp_block.cpp` | **New** equivalence + decision tests |

**Not modified:** `Visual_update_One_Point_ransac_e` (batch), WO validation, Jacobians, noise, RANSAC thresholds/sampling policy, NAM/VMT/GlobalSLAM.

---

## 6. Preserved RANSAC policies

Unchanged: `p_at_least_one_spurious_free=0.99`, thresholds `σ/1.2`, adaptive `n_hyp`, random match selection, low-/high-innovation batch updates, rescue χ² gate, quaternion/Euler paths, attitude-coupling flag.

---

## 7. Numerical kernel equivalence results

Tolerances (set a priori): abs matrix/state **5×10⁻⁹** / **1×10⁻⁸**.

Coverage: Euler/quat × attitude coupling on/off; landmark first/mid/last; N∈{5,25,100,150}; anchors; opposite quaternion; anisotropic `R`; prior `(x,P)` immutability; negative controls (wrong `j`, omitted landmark).

[`tables/numerical_equivalence.csv`](tables/numerical_equivalence.csv) — all **PASS**. Isolated bench max \|ΔK\| ≤ 5.6×10⁻¹⁷, \|ΔS\| ≤ 3.6×10⁻¹⁵, \|ΔW\|=0 across the N/hyps grid.

---

## 8. Complete RANSAC decision equivalence results

Fixed deterministic hypothesis sequence (features + anchors) comparing dense vs block hypothetical states → identical inlier sets and best support. Negative controls detect wrong indexing / omitted correlations.

[`tables/ransac_decision_equivalence.csv`](tables/ransac_decision_equivalence.csv) — **PASS**. No material decision divergence observed.

---

## 9–11. Isolated computational benchmarks and scaling

Build: `g++ -O2 -DNDEBUG` + production helper object, netlib BLAS, warm-up, 40 reps, interleaved dense/block.

Representative (median):

| N | n | hyps | dense ms | block ms | speedup |
|--:|--:|-----:|---------:|---------:|--------:|
| 25 | 88 | 30 | 0.601 | 0.032 | 18.7× |
| 100 | 313 | 30 | 6.775 | 0.077 | **87.6×** |
| 100 | 313 | 100 | 22.59 | 0.259 | 87.3× |
| 150 | 463 | 30 | 15.01 | 0.112 | 134.5× |
| 250 | 763 | 30 | 41.82 | 0.178 | 234.7× |

Dense scales ~O(hyps · n²); block ~O(hyps · n · 16) (13+3 columns). Exceeds PERF-A1’s ~30× (A1’s hyp microbench still densified `Hi` inside the “block” path for `S=Hi*W`).

Full grid: [`tables/kernel_scaling.csv`](tables/kernel_scaling.csv). Plots: [`plots/kernel_vs_N_hyps30.png`](plots/kernel_vs_N_hyps30.png), [`plots/speedup_vs_N.png`](plots/speedup_vs_N.png), [`plots/kernel_vs_hyps_N100.png`](plots/kernel_vs_hyps_N100.png).

---

## 12–15. Operational benchmark

**Configuration reference (A8 QUAD-Q):** `earth_aerial.wbt`, continuous oval, multirotor 5 m/s, rigid payload, Mode 1, quaternion, 1-Point RANSAC on. Historical `visual.csv`: median `correct_ms=12.263`, `total_ms=22.742`, `N≈101`, `n_matches≈47`.

**This slice:** production helper integrated; optional profile fields for hyp timing. Matched live Webots before/after **not** repeated (~4.5 min/run; would need dual builds). Instead:

1. **Operational fixture** ([`scripts/operational_hyp_fixture.cpp`](scripts/operational_hyp_fixture.cpp)) at N∈{100,120,150,167}, hyps∈{30,60,100}: matrix speedups 87–152×; loop with cheap classification proxy still 77–139× ([`tables/operational_comparison.csv`](tables/operational_comparison.csv)).
2. **A8-based estimate:** at N≈100 and ~30 hyps, dense hyp matrix ≈6.8 ms of the 12.3 ms correction → after I1a ≈0.08 ms → **~6.7 ms/frame** saved on the matrix stage alone ([`plots/estimated_operational_impact.png`](plots/estimated_operational_impact.png)).

Real `Find_matches_below_a_treshold` is heavier than the fixture proxy, so **end-to-end hyp-loop** speedup will be lower than matrix speedup; the **absolute millisecond save on the matrix stage remains**.

Estimation accuracy/robustness: no live re-compare; equivalence tests + unchanged policies imply no intentional accuracy change. Numerical Δx_hyp ≪ gate thresholds.

---

## 16. Memory allocation and copying findings

- Eliminated per-hypothesis dense `Hi(2×n)` allocation/zeroing on the hyp path.
- `W`/`K` are `n×2` (vs previous `H_P` 2×n plus `P*Hi.t()`).
- Prior `P` still not copied during hyp generation.
- Rescue path still builds dense `Hi` (out of scope).
- Optional profile timers are TLS + disabled by default.

---

## 17. Build and regression results

```text
colcon build --packages-select localslam --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
ctest  →  48/48 PASS
```

Includes: new I1a tests, RANSAC FeatPrediction A2.2, visual Jacobian A2, Jacobian audit A4, quat A5/A7b/A8, full LocalSLAM suite. Quaternion remains default; Euler supported. NAM/VMT/GlobalSLAM untouched.

Log: [`logs/ctest_full.txt`](logs/ctest_full.txt).

---

## 18. Exact files created or modified

**Modified**

- `src/localslam/src/ekf_visual_update_With_validation.cpp`
- `src/localslam/src/visual_profile.hpp`
- `src/localslam/CMakeLists.txt`

**Created (source)**

- `src/localslam/src/ekf_visual_hyp_block.hpp`
- `src/localslam/src/ekf_visual_hyp_block.cpp`
- `src/localslam/test/test_perf_i1a_hyp_block.cpp`

**Created (evidence)**

- `docs/evidence/lslam-perf-i1a/REPORT.md` (this file)
- `docs/evidence/lslam-perf-i1a/tables/*.csv`
- `docs/evidence/lslam-perf-i1a/plots/*.png`
- `docs/evidence/lslam-perf-i1a/scripts/{hyp_kernel_bench,operational_hyp_fixture}.cpp`
- `docs/evidence/lslam-perf-i1a/logs/*`

---

## 19. Remaining limitations

- No matched live Webots before/after under identical sensor streams (fixture + A8 estimate instead).
- Adaptive hyp counts vary frame-to-frame; savings scale with hyps × n².
- Rescue high-innovation still uses dense `Hi*P`.
- Batch LI/HI updates still dense (PERF-I1b).
- Classification cost not fully timed in production in this slice (profile fields ready for a follow-up capture).

---

## 20. GO/NO-GO for PERF-I1b

**GO** for PERF-I1b (block-wise / structure-exploiting **batch** visual correction, reuse of `H_P` for `K`).

I1a establishes production-ready block helpers and verification patterns reusable for multi-observation `W` assembly without changing estimator math.

---

## Technical summary

1. **Optimization:** Block-wise single-observation hyp `W`, `S`, `K`; no dense `Hi` on hyp path; anchors robot-only.
2. **Equivalence:** PASS (abs errors ≪ 5e-9; bench near machine epsilon).
3. **RANSAC decisions:** PASS on fixed sequences; no material diffs.
4. **Isolated speedup:** ~18× (N=25) to ~235× (N=250) at 30 hyps; **~88× at N=100**.
5. **Hyp generation:** fixture loop ~79× at N=100/30 hyps (proxy class); live hyp wall time not remeasured.
6. **Visual correction:** A8 baseline 12.3 ms med; est. ~5.6 ms after matrix save (~2.2×) assuming ~30 hyps.
7. **Total visual:** A8 22.7 ms → est. ~16.0 ms (~1.4×) under same assumption.
8. **Accuracy:** policies/math preserved; no live RMSE delta; state errors far below gates.
9. **Memory:** avoid 2×n `Hi` per hyp; smaller `n×2` temporaries.
10. **Regression:** **48/48 PASS**.
11. **Files:** see §18.
12. **Blockers:** none for I1b; optional live profile capture for tighter e2e numbers.
13. **PERF-I1b:** **GO**.
