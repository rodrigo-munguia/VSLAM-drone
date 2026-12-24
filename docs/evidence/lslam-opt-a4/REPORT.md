# LSLAM-OPT-A4 — Comprehensive remaining Jacobian audit

**Slice:** LSLAM-OPT-A4  
**Module:** LocalSLAM  
**Predecessors:** A1 (prediction Jac), A2 (trajectory), A3a (process noise audit)  
**Date:** 2026-12-24  
**Verdict:** **PASS**  
**Recommendation:** **GO** for controlled estimation benchmarking (math gates only; no trajectory claim)

Process-noise model unchanged (A3a). A1 prediction corrections preserved. No noise retuning. No commit/push.

---

## 1. Executive summary

A source-derived inventory of **22** Jacobian / derivative artifacts was established. All **active and conditionally active UAV** Jacobians were analytically characterized and numerically verified (or retained from prior A1/A2 PASS evidence).

**Two confirmed implementation defects were corrected:**

1. **`Jac_e_init_feat_func` (delayed depth init):** attitude derivatives used `Jac_euler_2_rotMat_transpose_by_P` (∂(Rn2r·p)/∂e) where the nominal map requires `Jac_euler_2_rotMat_by_P` (∂(Rr2n·p)/∂e). Pre-fix FD worst attitude error ≈ **23–34**; post-fix **< 5×10⁻⁵**.
2. **`Projection_model` distortion Jacobian:** `Jac_Distort_a_point` was evaluated at **distorted** `uvd` instead of undistorted `uv`. Latent for \(k_1,k_2\neq 0\) (production UAV YAML uses zero distortion). Fixed evaluation point; FD PASS for zero and nonzero radial distortion.

Default UAV init path (`undelayed_range` / horizontal-plane) and visual update `Jac_e_uv_XYZ` (A2) remain correct. Linear measurement H matrices are exact selectors / analytic forms. Full LocalSLAM suite **37/37 PASS**.

---

## 2. Initial repository status

| Item | Value |
|------|-------|
| HEAD | `af48a7a101348ecacf892056319d1040fd1884b8` |
| Pre-existing WT | A1 LocalSLAM prediction Jac + tests (uncommitted) |
| Evidence | `docs/evidence/lslam-opt-a4/initial_status.txt` |

---

## 3–4. Jacobian inventory and classification

Machine-readable matrix: `tables/jacobian_verification_matrix.csv`.

| Class | Count (approx) | Examples |
|-------|---------------:|----------|
| Active UAV default | 12 | PRED-NOISE, ATT/ALT/SPD H, VIS chain, INIT-HORIZ, ODOM publish |
| Conditionally active | 4 | RANGE-H, XY-H, INIT-DEPTH (`delayed`), VIS attitude cols |
| Previously validated retained | 3 | A1 pred F, A1 P-aug, A2 `Jac_e_uv_XYZ` |
| Legacy inactive | 5 | PRED-DIFF, PRED-QUAT, ATT-QUAT-H, SPD-QUAT-dq, … |

Inactive legacy paths were inventoried; **not modified**.

---

## 5–6. Measurement Jacobians and linearization points

| Measurement | \(h(x)\) | H | Lin. point | Result |
|-------------|---------|---|------------|--------|
| Attitude Euler | \(h=e\) | \(I\) on cols 1:3 | pre-update \(x\) | PASS |
| Altitude | \(h=z\) | \(H_{0,9}=1\) | pre-update | PASS |
| External XY | \(h=[x,y]\) | cols 7,8 | pre-update | PASS |
| Speed (Euler) | \(h=v_b\) | \(I\) on 10:12 | pre-update | PASS |
| Range-to-base | \(h=\sqrt{x^2+y^2}\) | \([x/r,y/r]\) | pre-update | PASS (FD) |

Sequential modality updates use the post-previous-correction state as the prior for the next update — **correct EKF sequencing**, not accidental posterior linearization of the same measurement.

---

## 7. Visual observation Jacobians

Chain: \(P_c = R_{n2c}(m-r)-R_{r2c}t_{c2r}\) → pinhole → Distort → `duv/dx`, `duv/dy`.

- **`Jac_e_uv_XYZ`:** retained A2 correction (`transpose_by_P` for \(R_{n2r}\) path). Regression `test_visual_jacobian_attitude_coupling_a2` PASS.
- **`Projection_model` / `Jac_Distort_a_point`:** see defect #2; A4 FD PASS after fix.
- Predicted visual observations and Jacobians share the same pre-update vehicle/landmark state in production update paths.

---

## 8–9. Feature initialization and augmentation

### Default: horizontal-plane range init (`Jac_e_init_feat_wr_horizontal`)

- Nominal: \(p = p_C + \lambda m\), \(\lambda = r_{\mathrm{eff}} v_z/m_z\).
- Uses **`by_P`** correctly (documented).
- Existing FD test retained; A4 dense augmentation reference PASS (\(P_{xm}=P G_x^\top\), \(P_{mm}=G_x P G_x^\top + G_z R G_z^\top\)).

### Conditional: delayed depth init (`Jac_e_init_feat_func`)

- Nominal: \(p = p_C + d\,m\), \(m=\mathrm{normalize}(R_{r2n}R_{c2r}h_c)\).
- **Defect:** attitude derivatives used `transpose_by_P` (wrong for \(R_{r2n}\)).
- **Fix:** switch both \(P_r\) and \(t_{c2r}\) attitude Jacobians to `by_P` (aligned with horizontal init and A2 comments).
- Mean landmark from triangulation vs ray-depth Jac remains a **modeling approximation** (documented; not redesigned).

### Linearization / call order note

Delayed path augments \(x\) with the new landmark **before** calling `Jac_e_init_feat_func`; the Jac only reads Euler/uses robot indices 0–12 — still consistent for robot blocks. Documented as fragile sequencing, not altered.

---

## 10. Auxiliary Jacobians

Rotation helpers, inverse projection, odometry publish Jacobians verified (helpers via consumers; odom via `test_odometry_conversions`).

---

## 11–15. Pre/post evidence and corrections

| Defect | Pre-fix | Correction | Post-fix |
|--------|---------|------------|----------|
| INIT-DEPTH attitude Jac | FD worst ≈ 23–34 | `by_P` in `Jac_e_init_feat_func` | FD < 5e-5 |
| Projection Distort Jac eval point | Jac@`uvd` when \(k\neq 0\) | Jac@undistorted `uv` | FD PASS zero/nonzero \(k\) |

Artifacts: `tables/pre_fix_a4.txt`, `tables/post_fix_a4.txt`, XML companions.

**A1 prediction:** `test_prediction_jacobian_a1` PASS (retained).  
**A2 visual:** PASS.  
**Process noise:** unchanged.

---

## 16–17. Build and regressions

| Gate | Result |
|------|--------|
| `colcon build --packages-select localslam` | Success |
| Full LocalSLAM gtests | **37/37 PASS** |
| New `test_jacobian_audit_a4` | 7/7 PASS |
| Public interfaces / config defaults | Unchanged |

---

## 18. Files created or modified

**Modified (surgical)**

- `src/localslam/src/ekf_Jacobians.cpp` — delayed init attitude Jac helpers
- `src/common/Vision/vision.cpp` — Projection_model Distort Jac evaluation point
- `src/localslam/CMakeLists.txt` — register A4 test

**Created**

- `src/localslam/test/test_jacobian_audit_a4.cpp`
- `docs/evidence/lslam-opt-a4/**`

**Preserved A1 WT changes** (prediction Jac) untouched in intent.

---

## 19. Preserved modeling assumptions

- Nominal motion + A1 discrete \(F\).
- Existing process-noise \(U=(\sigma\Delta t)^2\) (A3a).
- Horizontal-plane range init geometry.
- Visual attitude update gating flag.
- Zero-distortion production camera defaults (Distort Jac fix is behavior-neutral at \(k=0\)).

---

## 20. Remaining limitations

1. Delayed init **mean** from stereo triangulation vs **Jac** for ray-depth model — approximation, not fixed.
2. Legacy mobile/quat predictors not audited numerically.
3. Nonzero lens distortion rarely exercised in production UAV YAML; Distort/Projection fix is prophylactic.
4. No trajectory accuracy claim from this slice.
5. `ekf_rangetobase_update (conflicted).cpp` duplicate file remains untracked hygiene (not used by build).

---

## 21. GO / NO-GO

**GO** for controlled estimation benchmarking after A1+A4 mathematical corrections.

**PASS** against §18 acceptance: complete inventory; all active/conditional UAV Jacobians derived and numerically verified; init + augmentation covered; defects corrected with regressions; A1 preserved; build/tests green; models/defaults preserved.

---

## Concise technical summary

1. **Identified:** 22 Jacobian artifacts.  
2. **Verified active/conditional UAV:** all required (linear H, VIS A2, INIT-HORIZ, INIT-DEPTH, proj/distort, aug, odom, A1 pred).  
3. **Retained:** A1 prediction F/P; A2 `Jac_e_uv_XYZ`.  
4. **Legacy inactive:** 5 inventoried, unmodified.  
5. **Defects:** delayed-init wrong rot helper; Projection Distort Jac at wrong point.  
6. **Corrections:** `by_P` in `Jac_e_init_feat_func`; Jac@`uv` in `Projection_model`.  
7. **Init:** default horizontal OK; delayed fixed.  
8. **Augmentation:** dense \(G_x/G_z\) reference PASS.  
9. **Before/after:** delayed att FD ~23 → <5e-5.  
10. **Tests:** 37/37 LocalSLAM PASS.  
11. **Blockers:** none for math gates.  
12. **GO** for benchmarking; no commit/push.
