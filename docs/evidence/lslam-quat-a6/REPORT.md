# LSLAM-QUAT-A6 — Quaternion feature initialization and state augmentation

**Slice:** LSLAM-QUAT-A6  
**Module:** LocalSLAM  
**Predecessor:** LSLAM-QUAT-A5 (PASS)  
**Euler baseline:** `31b3721d13af01cd352a6c636f6fdd58e2da123a`  
**Date:** 2026-12-24  
**Verdict:** **PASS**  
**Recommendation:** **GO** for LSLAM-QUAT-A7 (system init / operational integration), gate remains closed  

**Design:** [`docs/design/localslam-quaternion-attitude.md`](../../design/localslam-quaternion-attitude.md)  
**Tables:** [`tables/`](tables/)  
**Logs:** [`logs/`](logs/)

Operational quaternion mode **disabled**. No commit/push. System initialization **not** implemented.

---

## 1. Executive summary and verdict

Quaternion-mode horizontal-plane and delayed ray-depth initialization Jacobians preserve production geometry and OPT-A4 rotation-derivative direction, with existing covariance augmentation equations and radial-null preservation under a consistent prior.

| Gate | Result |
|------|--------|
| Init path inventory | PASS |
| Horizontal geometry \(R(q)^\top\) | PASS |
| Delayed ray-depth + triangulated mean distinction | PASS |
| Anchor path representation-independent | PASS (documented) |
| Analytical \(G_q\) vs FD | PASS (\(\\sim5\\times10^{-8}\)) |
| \(\\partial\\lambda/\\partial q\) included | PASS |
| Euler↔quat landmark mean | PASS |
| Dense aug vs production | PASS (exact) |
| \(q^\top P_{qm}\\approx 0\) | PASS |
| Init → visual component integration | PASS |
| Full LocalSLAM suite | **44/44 PASS** |
| Gate closed; NAM/VMT/GlobalSLAM untouched | PASS |

**Verdict: PASS.**

---

## 2. Initial repository status

| Item | Value |
|------|-------|
| HEAD | `31b3721` |
| Pre-existing WT | A2–A5 uncommitted |
| This slice | Init Jac + dispatch + tests + docs |
| NAM/VMT/GlobalSLAM | **0** files |

See `logs/initial_status.txt`.

---

## 3. Complete feature and anchor initialization inventory

See `tables/init_path_inventory.csv`.

---

## 4. Existing initialization geometry and uncertainty assumptions

Horizontal: \(p=p_C+\\lambda m\), \(\\lambda=r_{\\mathrm{eff}} v_z/m_z\), \(R_y=\\mathrm{diag}(\\sigma_{uv}^2,\\sigma_{uv}^2,\\sigma_{\\mathrm{depth}}^2)\).  
Delayed: triangulated \(p\) mean; Jac/cov from ray-depth with fixed depth (approximation retained).  
Augmentation: \(P_{xm}=P G_x^\top\), \(P_{mm}=G_x P G_x^\top + G_z R G_z^\top\).

---

## 5–6. Quaternion horizontal-plane init + Jacobians

\(R_{r2n}=R(q)^\top\); \(G_q=\\partial p_C/\\partial q + m\\,\\partial\\lambda/\\partial q + \\lambda\\,\\partial m/\\partial q\) via A2 \(R^\top\) rotated-vector Jac. Measurement cols for \(uv\), \(r_{\\mathrm{eff}}\) match Euler structure.

---

## 7–8. Delayed initialization

Nominal triangulation uses quat \(R_{n2c}\), \(t_{c2n}\). Uncertainty Jac `Jac_q_init_feat_func` uses ray-depth with OPT-A4 \(R^\top\) direction (not \(R\)).

---

## 9. Anchor initialization

`Visual_update_e_init_anchors` promotes converged XYZ feats — **no** attitude Jacobian. Unchanged.

---

## 10. Reused A2 mathematics

`rotated_vector_R_transpose_quaternion_jacobian`, `rn2r_from_quaternion_state`, `range_horizontal_plane_lambda`.

---

## 11. Euler–quaternion nominal equivalence

Horizontal and delayed ray-depth landmark means: \(\\|e\\|<10^{-9}\) for matched attitudes.

---

## 12. Numerical derivative verification

| Mechanism | Cases | \(\\max\\|e\\|\) | Tol |
|-----------|------:|----------------:|----:|
| Horizontal | 3 | \(5.55\\times10^{-8}\) | \(5\\times10^{-4}\) |
| Delayed | 1 (+depth FD) | \(5.21\\times10^{-8}\) | \(5\\times10^{-4}\) |

Wrong-order / omitted-\(\\lambda\) controls detect failures.

---

## 13. Physical derivative equivalence

\(G_e \\approx G_q\\,(\\partial q/\\partial e)\) away from singularities — PASS (\(<5\\times10^{-3}\)).

---

## 14–16. Augmentation, dense reference, radial null

Production `test_augment_horizontal_landmark` vs dense reference: **exact** \(P\) match. Prior radial null \(\\Rightarrow\) \(P_{qq}q\\approx0\), \(q^\top P_{qm}\\approx0\). Quaternion mean unchanged by append.

---

## 17. Component-level integration

Predict → horizontal aug → project → visual WO-val: finite, \(\\|q\\|=1\), landmark near expected \(uv\).

---

## 18. Euler regression results

**44/44** LocalSLAM `ctest` PASS (incl. OPT-A1/A4, horizontal-plane, QUAT-A2–A5).

---

## 19. Operational readiness gate status

`kQuaternionEstimationReady=false`.

---

## 20. Exact files created or modified

### Created

| File | Role |
|------|------|
| `ekf_quat_init.hpp/cpp` | Nominal + Jac_q init |
| `test/test_quat_init_a6.cpp` | FD, equiv, aug, integration |
| `docs/evidence/lslam-quat-a6/*` | This evidence |

### Modified

| File | Change |
|------|--------|
| `ekf_Jacobians.hpp/cpp` | `Jac_visual_init_*` dispatch |
| `ekf_visual_init_feats.cpp` | Quat `Rn2r` + Jac dispatch |
| `ekf.hpp/cpp` | `test_augment_horizontal_landmark` |
| `CMakeLists.txt` | Source + gtest |
| `docs/design/localslam-quaternion-attitude.md` | A6 section |

NAM / VMT / GlobalSLAM unchanged.

---

## 21. Remaining limitations and deferred obligations

| Item | Status |
|------|--------|
| System init Modes 0/1/2 | Deferred A7 |
| Open readiness gate / production dispatch | Deferred A7 |
| A4/A5 deferred fixtures (NAM posterior, per-aux normalize, RANSAC) | Still deferred |

---

## 22. Recommended scope for LSLAM-QUAT-A7

1. Quaternion system initialization and initial \(P_{qq}\)  
2. Historical attitude / rate buffers under quat  
3. Production dispatch of predict / attitude / visual / init  
4. Odometry / diagnostics / plot compatibility  
5. Readiness-gate checklist and controlled enablement  

---

## Concise technical summary

1. **Mechanisms:** horizontal-plane range init; delayed triangulated mean + ray-depth Jac; anchors unchanged.  
2. **Adaptations:** \(R(q)^\top\) geometry; `Jac_q_init_*`; dispatch in `ekf_visual_init_feats`.  
3. **Reused:** A2 \(R^\top\) rotated-vector Jac; existing aug equations; OPT-A4 delayed direction.  
4. **Horizontal:** \(\\partial\\lambda/\\partial q\) verified; FD \(\\sim5.6\\times10^{-8}\).  
5. **Delayed:** ray-depth Jac FD \(\\sim5.2\\times10^{-8}\); triangulated mean separate.  
6. **\(H\) FD:** both mechanisms PASS.  
7. **Equivalence:** Euler↔quat landmark means match.  
8. **Aug cov:** dense ref exact; indexing preserved.  
9. **Constraints:** radial null on \(P_{qq}\), \(P_{qm}\).  
10. **Integration:** init→predict→visual PASS.  
11. **Euler suite:** 44/44 PASS.  
12. **Files:** `ekf_quat_init.*`, init wiring, tests, design + report.  
13. **Blockers:** system init, dispatch, gate.  
14. **A7:** **GO**, gate stays closed.
