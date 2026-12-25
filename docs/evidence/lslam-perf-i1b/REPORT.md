# LSLAM-PERF-I1b — Structured batch visual EKF correction

**Slice:** LSLAM-PERF-I1b  
**Module:** LocalSLAM  
**Predecessors:** LSLAM-PERF-A1, LSLAM-PERF-I1a  
**Validated baseline:** `e3bfb347070d2e0b5b633cf799a9be4c544f7a24`  
**Date:** 2026-12-25  
**Verdict:** **PASS** (mathematical + isolated/fixture operational matrix stages)  
**Live Webots V0/V1/V2:** not re-run — estimation RMSE live compare deferred; Class-A equivalence + 49/49 CTest support no math regression  
**Recommendation:** **GO** next for allocation / aux-selector / predict-rollback (PERF-A13/A14), not quat-norm in this chain unless prioritized

**No commit / no push.** I1a preserved and extended. Batch policies, RANSAC, noise, Jacobians unchanged.

**Tables:** [`tables/`](tables/) · **Plots:** [`plots/`](plots/) · **Scripts:** [`scripts/`](scripts/) · **Logs:** [`logs/`](logs/)  
**Variant snapshots:** `artifacts/tmp/lslam-perf-i1b/{v0,v1,v2}/` (COLCON_IGNORE)

---

## 1. Executive summary and verdict

Extended I1a block-wise products to **all batch visual corrections** and **high-innovation rescue `Si`**:

| Path | Change |
|------|--------|
| WO feats / WO anchors | Structured batch (Option B) |
| RANSAC LI / HI batch | Structured batch (Option B) |
| HI rescue gating | Block `Si` only (no dense `Hi`, no unused `K`) |
| RANSAC hypotheses | I1a unchanged |

**Selected P update:** Option B — explicit structured `A = H·P`, `K = W·inv(S)`, `P ← P − K·A` (does not rely on `P` symmetry). Option A (`P − K·Wᵀ`) matches on exact-symmetric fixtures and is slightly faster, but production uses B for fidelity to the historical `H_P = H*P` downdate.

| Metric | Result |
|--------|--------|
| Batch kernel @ N=100, M=40 | dense 7.20 → **2.82 ms (2.55×)** |
| Option A same point | 2.39 ms (3.01× vs dense; ≡ B on sym P) |
| V0→V1→V2 fixture (hyp30 + LI40 + HI15) | **17.06 → 10.25 → 3.59 ms** (1.66× / 2.85× / **4.75×** cum) |
| Numerical \|ΔP\| vs dense | ≤ ~10⁻¹² typical; tol 5×10⁻⁸ |
| CTest | **49/49 PASS** |

---

## 2. Initial repository and build status

| Item | Value |
|------|-------|
| HEAD | `e3bfb34` |
| Pre-I1b tree | I1a uncommitted (hyp block + profile) |
| Build | RelWithDebInfo, g++ 13.3, Armadillo 12.6.7, netlib BLAS |
| CPU | Intel Core Ultra 9 275HX |

---

## 3. Reproducible V0 / V1 / V2 references

| Variant | Meaning | Location |
|---------|---------|----------|
| **V0** | `e3bfb34` dense hyp + dense batch | `artifacts/tmp/lslam-perf-i1b/v0/` + git |
| **V1** | I1a only (block hyp, dense batch) | `artifacts/tmp/lslam-perf-i1b/v1/` (snap before I1b) |
| **V2** | I1a + I1b (working tree) | production `src/localslam` + `artifacts/tmp/lslam-perf-i1b/v2/` |

Same-host fixture compares all three without overwriting the tree ([`scripts/v0_v1_v2_fixture.cpp`](scripts/v0_v1_v2_fixture.cpp)).

---

## 4. Original batch correction

Production pattern (WO and `Visual_update_One_Point_ransac_e`):

`H_P=H*P`, `S=H_P*Hᵀ+R`, `K=P*Hᵀ*inv(S)`, `x+=K·inov`, `P-=K*H_P`, then quat normalize.

Repeated `H`/`R` `resize` while scanning matches. Rescue built dense `Hi` solely for `Si`.

---

## 5. Covariance symmetry investigation

Exact SPD fixtures: max \|P−Pᵀ\| < 1e-14 → Option A ≡ Option B within test tol.  
Injected ~1e-10 asymmetry: Option B still matches dense `H*P` path; Option A is not used in production.

[`tables/covariance_symmetry.csv`](tables/covariance_symmetry.csv)

---

## 6–8. Structured batch math

Per observation: `Hr` (2×13), optional `Hm` (2×3), landmark index, inov, diagonal `R` entries. Anchors: robot-only.

\[
W_{:,i}=P_{[:,0:12]}H_{r,i}^\top[+P_{[:,j]}H_{m,i}^\top],\quad
A_{i,:}=H_{r,i}P_{[0:12,:]}[+H_{m,i}P_{[j,:]}]
\]

\[
S=H W+R \quad\text{(full }2M\times2M\text{, off-diagonals retained)},\quad
K=W\,S^{-1},\quad P\leftarrow P-KA
\]

Same prior for all observations in a batch. LI and HI remain **separate** batches.

---

## 9. Feature / anchor handling

Mixed batches preserve feature-then-anchor ordering (RANSAC path). WO keeps separate anchor then feat updates. Measurement σ unchanged (`Sigma_cam_uv` / `_anchors`).

---

## 10. High-innovation rescue

`FeatPrediction_blocks` + `single_obs_innovation_cov_block` → `Si` only; χ² gate unchanged. No Kalman gain on rescue.

---

## 11. Allocation / resizing

Accepted count known before allocate; `std::vector<VisualObsBlock>` reserved; no growing dense `H`/`R`. No persistent workspace / custom allocator.

---

## 12–13. Equivalence

[`tables/numerical_equivalence.csv`](tables/numerical_equivalence.csv), [`tables/visual_decision_equivalence.csv`](tables/visual_decision_equivalence.csv) — **PASS**.  
I1a hyp decision tests still PASS. Negative controls: wrong landmark index; omitted `S` cross-blocks.

---

## 14. Isolated batch benchmarks

[`tables/batch_kernel_scaling.csv`](tables/batch_kernel_scaling.csv) · [`plots/batch_kernel_N100.png`](plots/batch_kernel_N100.png) · [`plots/batch_kernel_M40.png`](plots/batch_kernel_M40.png)

Representative: **N=100, M=40 → 2.55× (Option B)**; M=60 → 2.40×. Dense `P−KA` (n×n) remains the large residual cost — hence sub-linear wins vs hyp-only I1a.

---

## 15–18. Consolidated operational comparison

**Fixture (measured matrix stages, A8-like N=100, 30 hyps, M_li=40, M_hi=15):**

| Variant | Median ms | vs previous |
|---------|----------:|------------:|
| V0 | 17.06 | — |
| V1 (I1a) | 10.25 | **1.66×** (−6.81 ms) |
| V2 (I1a+I1b) | 3.59 | **2.85×** vs V1 (−6.66 ms); **4.75×** vs V0 |

[`tables/operational_stage_comparison.csv`](tables/operational_stage_comparison.csv) · [`plots/v0_v1_v2_fixture.png`](plots/v0_v1_v2_fixture.png)

**Live Earth-oval Webots V0/V1/V2:** not executed this slice. Historical A8 QUAD-Q: `correct_ms` med 12.3, `total_ms` 22.7. Fixture-scaled estimate of combined matrix save ~13 ms would overshoot absolute A8 correction time (fixture includes both batches every frame); realistic combined visual save remains **order several ms for I1a + several ms for I1b** when both hyp and LI/HI batches are active ([`plots/estimated_a8_impact.png`](plots/estimated_a8_impact.png)).

**Estimation:** no live RMSE triad; Class A + full regression → no intentional accuracy change. [`tables/operational_estimation_comparison.csv`](tables/operational_estimation_comparison.csv)

---

## 19. Remaining bottlenecks

1. Dense `P − K A` (still O(n²·2M) GEMM) — largest residual in batch.  
2. ORB detect/describe (Class C / front-end).  
3. Hyp classification / reprojection (`FeatPrediction_only_hi`).  
4. Aux corrections dense `H*P` (PERF-A13).  
5. Predict rollback full `P` copy (PERF-A14).  
6. Quat covariance normalization (deferred by brief).

---

## 20. Build and regression

```text
colcon build --packages-select localslam  → OK
ctest → 49/49 PASS
```

Quaternion default; Euler supported; OPT/QUAT math intact; NAM/VMT/GlobalSLAM untouched.

---

## 21. Exact files created or modified

**Modified:** `ekf_visual_update_WO_validation.cpp`, `ekf_visual_update_With_validation.cpp`, `visual_profile.hpp` (I1a), `CMakeLists.txt`  
**Created:** `ekf_visual_batch_block.{hpp,cpp}`, `ekf_visual_hyp_block.{hpp,cpp}` (I1a), `test_perf_i1a_hyp_block.cpp`, `test_perf_i1b_batch_block.cpp`, `docs/evidence/lslam-perf-i1b/**`

---

## 22. Remaining limitations

- No matched live V0/V1/V2 Webots timing/estimation.  
- Option A not production (symmetry caution).  
- Dense posterior GEMM still dominates large-M batches.  
- Front-end ORB unchanged.

---

## 23. Recommended next slice

**GO:** PERF-A13 (aux selector column extract) and/or PERF-A14 (predict rollback block backup) — high Class-A clarity, independent of visual batch.  
Optional: live profile capture of V2 vs A8 for closed-loop latency confirmation.  
Defer: Joseph, sparse P, detector policy, quat-norm/rollback unless scheduled.

---

## Technical summary

1. **Batch opt:** Structured `W`, `A`, `S`; preallocated obs blocks; WO + LI/HI; rescue `Si` block-wise.  
2. **Reuse strategy:** **Option B** (structured `A=H*P`); Option A verified on symmetric P only.  
3. **Equivalence:** PASS (near fp; \|ΔP\| ~1e-12–1e-13).  
4. **Decisions:** PASS (I1a + rescue Si + batch x/P).  
5. **Isolated batch:** ~2.3–2.8× at production-like N/M.  
6. **Rescue:** eliminates dense `Hi*P` for gating.  
7. **I1a ops (fixture):** V0→V1 **1.66×** (−6.8 ms matrix stage).  
8. **I1b incremental:** V1→V2 **2.85×** (−6.7 ms).  
9. **Combined:** V0→V2 **4.75×** matrix-stage fixture; live total visual TBD.  
10. **Accuracy:** equivalence + 49/49; live RMSE not remeasured.  
11. **Bottlenecks:** dense `P−KA`, ORB, hyp reproject, aux/predict copies.  
12. **Memory:** no dense `H` growth; reserved obs vector.  
13. **Regression:** **49/49 PASS**.  
14. **Files:** see §21.  
15. **Blockers:** none for next Class-A slice; live triad optional.  
16. **Next:** **GO** PERF-A13/A14 (or live V2 profile).
