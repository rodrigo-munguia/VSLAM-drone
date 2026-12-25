# LSLAM-QUAT-A5 — Quaternion visual observations and measurement Jacobians

**Slice:** LSLAM-QUAT-A5  
**Module:** LocalSLAM  
**Predecessor:** LSLAM-QUAT-A4 (PASS)  
**Euler baseline:** `31b3721d13af01cd352a6c636f6fdd58e2da123a`  
**Date:** 2026-12-24  
**Verdict:** **PASS**  
**Recommendation:** **GO** for LSLAM-QUAT-A6 (feature init / operational integration), gate remains closed  

**Design:** [`docs/design/localslam-quaternion-attitude.md`](../../design/localslam-quaternion-attitude.md)  
**Tables:** [`tables/`](tables/)  
**Logs:** [`logs/`](logs/)

Operational quaternion mode **disabled**. No commit/push. Feature initialization **not** implemented.

---

## 1. Executive summary and verdict

Quaternion-mode visual observation Jacobians and correction wiring preserve production geometry, OPT-A4 distortion Jac evaluation, `Visual_update_attitude_update` semantics, and LocalSLAM \(P-KHP\) updates, with A4 post-correction normalize after successful visual batches.

| Gate | Result |
|------|--------|
| Geometry \(R(q)=R_{n2r}\) | PASS |
| Euler↔quat nominal \(uv\) | PASS |
| Analytical \(H_q,H_p,H_m\) vs FD | PASS (\(\\max\\|e\\|=4.08\\times10^{-7}\)) |
| Distortion Jac at undistorted \(uv\) | PASS (shared `Projection_model`) |
| Attitude coupling flag | PASS (zeros 4 quat cols; indirect via \(P\)) |
| Dense visual correction + normalize | PASS (\(\\sim5.5\\times10^{-9}\)) |
| Repeated predict/att/visual | PASS |
| Full LocalSLAM suite | **43/43 PASS** |
| Gate closed; NAM/VMT/GlobalSLAM untouched | PASS |

**Verdict: PASS.**

---

## 2. Initial repository status

| Item | Value |
|------|-------|
| HEAD | `31b3721` |
| Pre-existing WT | A2–A4 uncommitted |
| This slice | Visual Jac + match/update dispatch + tests + docs |
| NAM/VMT/GlobalSLAM | **0** changed files |

See `logs/initial_status.txt`.

---

## 3. Complete visual observation path inventory

See `tables/visual_path_inventory.csv`. Hardcoded Euler accesses adapted: match prediction `Rn2r`, `FeatPrediction` / `FeatPrediction_only_hi`, WO-val and 1-Point RANSAC Jacobian assembly. Feature init left Euler-only (out of scope).

---

## 4. Existing geometric conventions

\[
p_c = R_{r2c} R_{n2r} (m-r) - R_{r2c} t_{c2r},\quad uv=\mathrm{Projection\_model}(p_c)
\]

Match path uses equivalent \(T_{n2c}=r+R_{r2n}t_{c2r}\) form. Confirmed identical for orthonormal \(R_{n2r}\).

---

## 5. Quaternion nominal visual observation

`project_landmark_uv_quat` / match: \(R_{n2r}=R(q)\) via `rotation_matrix_body_to_nav`. No Euler conversion of \(q\).

---

## 6. Analytical Jacobian derivations

\[
H_q = J_{\mathrm{proj}} R_{r2c} \frac{\partial(R(q)\,d)}{\partial q},\quad
H_p=-J_{\mathrm{proj}} R_{r2c} R(q),\quad
H_m=J_{\mathrm{proj}} R_{r2c} R(q)
\]

Robot Jacobian 2×13: cols 0–3 attitude (or zero), 4–6 / 10–12 zero, 7–9 position. Landmark 2×3 unchanged structure.

---

## 7. Reused A2 quaternion mathematics

`rotated_vector_R_quaternion_jacobian` (includes \(J_n\)), `rotation_matrix_body_to_nav`, A4 `normalize_quaternion_state_covariance`.

---

## 8. Euler–quaternion nominal observation equivalence

Physically matched attitudes: \(\\|uv_E-uv_Q\\|<10^{-9}\) across identity, RPY, FW bank, near-singularity; lever + distortion. Wrong-\(R^\top\) negative control fails for non-identity attitudes.

---

## 9. Numerical Jacobian verification

| Item | Value |
|------|------:|
| Cases | 12 |
| \(\\max\\|H-H_{\\mathrm{FD}}\\|\) | \(4.08\\times10^{-7}\) |
| Tolerance | \(2\\times10^{-3}\) |
| Wrong \(R^\top\) control | Detected |

Log: `LSLAM_QUAT_A5_H_CASES=12 MAX_ABS_ERR=4.0751e-07`.

---

## 10. Physical perturbation equivalence

Away from singularities: \(H_e \\approx H_q \\,(\\partial q/\\partial e)\) with numerical \(\\partial q/\\partial e\) — max block error \(<5\\times10^{-3}\).

---

## 11. Visual attitude coupling behavior

| Flag | Direct \(H_q\) | Indirect via \(P\) |
|------|----------------|--------------------|
| ON | Nonzero cols 0–3 | Yes |
| OFF | Exact zero cols 0–3 | Yes (demonstrated) |

Matches Euler policy (zero attitude Jac cols; correlations remain).

---

## 12. Visual prediction and matching integration

`Visual_match_feats_by_descriptors_e` uses `rn2r_from_quaternion_state` when `quaternion_corrections_active()`. RANSAC `FeatPrediction_only_hi` / `FeatPrediction` take `use_quaternion`. Pre-A5 `FeatPrediction` overload retained for isolated tests.

---

## 13. Visual correction implementation

`Jac_visual_uv_XYZ` dispatch in WO-val feats/anchors and 1-Point RANSAC updates. Additive \(x+=K\\nu\), \(P-=K(HP)\). Normalize once per successful batch.

---

## 14–15. Augmented covariance and normalization

Dense independent reference vs production WO-val: \(\\max\\|P-P_{\\mathrm{ref}}\\|\\sim5.5\\times10^{-9}\); unit \(q\); radial null.

---

## 16. Repeated prediction and correction

5 cycles: A3 predict → visual WO-val → normalize — finite, \(\\|q\\|=1\).

---

## 17. Euler regression results

**43/43** LocalSLAM `ctest` PASS including OPT-A1/A4, visual coupling A2, RANSAC A2.2, QUAT-A2–A4.

---

## 18. Operational readiness gate status

`kQuaternionEstimationReady=false`. Config still refuses quaternion mode.

---

## 19. Exact files created or modified

### Created

| File | Role |
|------|------|
| `ekf_quat_visual.hpp/cpp` | Nominal + `Jac_q_uv_XYZ` |
| `test/test_quat_visual_a5.cpp` | FD, equiv, coupling, dense, loop |
| `docs/evidence/lslam-quat-a5/*` | This evidence |

### Modified

| File | Change |
|------|--------|
| `ekf_Jacobians.hpp/cpp` | `Jac_visual_uv_XYZ` dispatch |
| `ekf_visual_match_feats.cpp` | Quat `Rn2r` |
| `ekf_visual_update_WO_validation.cpp` | Dispatch + normalize |
| `ekf_visual_update_With_validation.cpp` | Dispatch + normalize + hi path |
| `ekf.hpp/cpp` | Visual test hooks |
| `ekf_visual_update.cpp` | Comment |
| `CMakeLists.txt` | Source + gtest |
| `docs/design/localslam-quaternion-attitude.md` | A5 section |

NAM / VMT / GlobalSLAM unchanged. Feature init sources untouched in mathematics.

---

## 20. Remaining limitations and deferred obligations

| Item | Status |
|------|--------|
| Quat feature / anchor init | Deferred A6 |
| Open readiness gate / production dispatch | Deferred |
| A4 deferred NAM posterior / per-aux fixtures | Still deferred |
| Full Webots quat smoke | Not authorized |

---

## 21. Recommended scope for LSLAM-QUAT-A6

1. Quaternion feature/anchor initialization Jacobians and state augmentation  
2. System init under quaternion layout  
3. Production dispatch behind readiness gate checklist  
4. Keep gate closed until init + visual + attitude + predict jointly verified  

---

## Concise technical summary

1. **Obs:** \(uv=\\mathrm{proj}(R_{r2c}R(q)(m-r)-R_{r2c}t_{c2r})\).  
2. **Adaptations:** \(R(q)=R_{n2r}\); match + Jac dispatch; A4 normalize after visual success.  
3. **Reused:** A2 rotated-vector Jac + \(J_n\); A4 normalize; shared `Projection_model`.  
4. **\(H\) FD:** 12 cases, \(\\max\\|e\\|=4.08\\times10^{-7}\).  
5. **Equivalence:** Euler↔quat \(uv\) match; \(H_e\\approx H_q\\partial q/\\partial e\).  
6. **Coupling:** flag zeros 4 quat cols; indirect \(P\) correction retained.  
7. **Dense corr:** \(\\sim5.5\\times10^{-9}\) vs reference.  
8. **Normalize:** unit + radial null after visual.  
9. **Euler suite:** 43/43 PASS.  
10. **Files:** `ekf_quat_visual.*`, visual path wiring, tests, design + report.  
11. **Blockers for ops:** init + gate + dispatch.  
12. **A6:** **GO**, gate stays closed.
