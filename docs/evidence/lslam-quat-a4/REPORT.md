# LSLAM-QUAT-A4 — Quaternion attitude measurement and shared post-correction normalization

**Slice:** LSLAM-QUAT-A4  
**Module:** LocalSLAM  
**Predecessor:** LSLAM-QUAT-A3 (PASS)  
**Euler baseline:** `31b3721d13af01cd352a6c636f6fdd58e2da123a`  
**Date:** 2026-12-24  
**Verdict:** **PASS**  
**Recommendation:** **GO** for LSLAM-QUAT-A5 (visual / init wiring), gate remains closed  

**Design:** [`docs/design/localslam-quaternion-attitude.md`](../../design/localslam-quaternion-attitude.md)  
**Tables:** [`tables/`](tables/)  
**Logs:** [`logs/`](logs/)

Operational quaternion mode **disabled** (`kQuaternionEstimationReady=false`). No commit/push.

---

## 1. Executive summary and verdict

Implemented nav→body relative 3-observation attitude update adapted from verified NAM, analytical \(H_q\) with \(J_n\), \(R_\theta\!\to\!R_{\mathrm{obs}}\) noise map preserving existing \(\sigma\) numerics, additive LocalSLAM \(P-KHP\) correction, and shared augmented covariance normalization after measurement corrections. Representation-independent aux updates call normalize when quaternion session hooks are active. Visual path commented only.

| Gate | Result |
|------|--------|
| NAM relative obs adapted to nav→body | PASS (`q_meas⊗conj(q_ref)`) |
| Analytical \(H\) vs FD | PASS (\(\max\\|e\\|=1.22\\times10^{-10}\), 20 cases) |
| Pre-update linearization / fixed \(q_{\mathrm{ref}}\) | PASS |
| Sign align + ambiguity reject | PASS |
| Existing \(\sigma_{\mathrm{att}}\), \(\sigma_{\mathrm{att\_yaw}}\) numerics | PASS |
| LocalSLAM \(P-KHP\) (not Joseph) | PASS |
| Additive direct-state correction | PASS |
| Dense aug normalize reference | PASS (\(\\sim4.7\\times10^{-9}\)) |
| Aux normalize (altitude) + Euler unchanged | PASS |
| Predict↔attitude loop finite | PASS |
| Full LocalSLAM suite | **42/42 PASS** |
| Gate closed; NAM/VMT untouched | PASS |

**Verdict: PASS.**

---

## 2. Initial repository status

| Item | Value |
|------|-------|
| HEAD | `31b3721` (Euler Jacobian baseline) |
| Pre-existing WT | A2 infra + A3 prediction (uncommitted) |
| This slice | Attitude obs/H/R, update, normalize, aux hooks, tests, design/evidence |
| NAM/VMT diff | **0 files** |

See `logs/initial_status.txt`.

---

## 3. Verified NAM attitude observation reference

Authoritative NAM pattern (navigation measurements):

- \(q_{\mathrm{ref}}=q_{\mathrm{prior}}\); sign-align measurement to reference  
- Relative: \(q_{\mathrm{rel}}=\mathrm{conj}(q_{\mathrm{ref}})\otimes q_{\mathrm{meas}}\) (body→world / right kinematics)  
- \(z=2E(q_{\mathrm{rel}})\); \(h(q_{\mathrm{prior}})=0\)  
- \(H_q=2E\,L(\mathrm{conj}(q_{\mathrm{ref}}))\,J_n\)  
- \(R_{\mathrm{obs}}=T R_\theta T^\top\), \(T=sI+[r]_\times\)  
- Post-correction \(J_n\) normalize on \(P_{qq}\), \(P_{qr}\)

LocalSLAM does **not** import NAM sources; adaptation is algebraic under \(q_{\mathrm{LS}}=\mathrm{conj}(q_{\mathrm{NAM}})\).

---

## 4. LocalSLAM convention adaptations

| Topic | Choice |
|-------|--------|
| Internal \(q\) | Navigation → body (A3) |
| Relative product | \(q_{\mathrm{meas}}\otimes\mathrm{conj}(q_{\mathrm{ref}})\) (left composition dual) |
| Innovation map | \(z_{\mathrm{NAM}}\approx -z_{\mathrm{LS}}\) under conjugation |
| Meas construction | ATT Euler → `Euler_to_Ra2b` → quat (yaw home / C1 preserved) |
| Frame basis | No extra sensor-frame remap beyond existing ATT→\(R_{n2r}\) path |
| Cov update | Keep LocalSLAM \(P-KHP\); do not adopt NAM Joseph |

See `tables/observation_adaptation.csv`.

---

## 5. Analytical measurement Jacobian derivation

With fixed \(q_{\mathrm{ref}}\) and \(h(q)=2E(\mathrm{normalize}(q)\otimes q_{\mathrm{ref}}^*)\):

\[
H_q = 2\,E\,R_{\mathrm{mult}}(q_{\mathrm{ref}}^*)\,J_n(q_{\mathrm{prior}})
\]

Non-attitude columns zero. Evaluated at pre-update state. Wrong-order control (NAM left multiply) fails FD of the LS observation function.

---

## 6. Measurement uncertainty transformation

| Parameter | Value source | Role |
|-----------|--------------|------|
| \(\sigma_{\mathrm{att}}\) | `PAR.Sigma_att_update` | Roll/pitch variance in \(R_\theta\) |
| \(\sigma_{\mathrm{att\_yaw}}\) | `PAR.Sigma_att_yaw_update` | Yaw variance in \(R_\theta\) |
| \(R_\theta\) | `euler_attitude_R_variances` | Unchanged numeric construction |
| \(R_{\mathrm{obs}}\) | \(T R_\theta T^\top\) | Relative-obs coordinates |

No retune. No undocumented regularization. Anisotropic \(R_\theta\) verified PSD/symmetric after \(T\) map.

**Decision recorded (no approval blocker):** \(R_\theta\) reuses Euler \(\sigma^2\) as relative-axis weights; for small innovations \(T\approx I\). External ATT still passes through Euler→DCM (existing interface), which can be ill-conditioned near pitch singularities — not introduced by \(H_q\).

---

## 7. NAM–LocalSLAM physical equivalence results

Under \(q_{\mathrm{LS}}=\mathrm{conj}(q_{\mathrm{NAM}})\) with matched relative increments:

| Check | Result |
|-------|--------|
| \(\\|z_{\mathrm{NAM}}+z_{\mathrm{LS}}\\|\) | \(<10^{-10}\) |
| \(R_{\mathrm{obs}}\) PSD / symmetry | PASS |
| Jacobian dual (right vs left) | Negative control detects swap |

Full estimator equivalence not required (different \(P\) update forms).

---

## 8. Numerical derivative verification

| Item | Value |
|------|------:|
| Cases | 20 (id, rpy, FW bank, near-sing, hover + 15 random) |
| Derivative columns | 4 (quat) + zero-block checks |
| \(\max\\|H-H_{\mathrm{FD}}\\|\) | \(1.22\\times10^{-10}\) |
| Tolerance | \(5\\times10^{-7}\) |
| Wrong-order negative control | Detected (\(\\Delta>10^{-3}\)) |
| Perturbation | \(\\varepsilon=10^{-6}\) central FD |

Log marker: `LSLAM_QUAT_A4_H_CASES=20 MAX_ABS_ERR=1.22167e-10`.

---

## 9. Quaternion attitude correction implementation

New: `EKF::Attitude_quat_nav_to_body_Update` in `ekf_attitude_update.cpp`.

- Snapshot \((x,P)\); restore on any failure  
- Align / reject ambiguous sign  
- \(S=HPH^\top+R_{\mathrm{obs}}\), \(K=PH^\top S^{-1}\), \(x+=K\nu\), \(P-=K(HP)\)  
- Then `normalize_quaternion_state_covariance`  
- Legacy `Attitude_quat_Update` remains quarantined / inactive  
- Not on production dispatch; test hook only

---

## 10. Augmented covariance normalization implementation

`localslam::normalize_quaternion_state_covariance`:

- \(J_n\) at raw \(q\); write unit \(q\)  
- Block update \(P_{qq}\), \(P_{qr}/P_{rq}\); leave \(P_{rr}\)  
- Failure leaves \((x,P)\) unchanged  
- Invoked by attitude update always after success; by aux via `apply_post_correction_quaternion_normalization()` iff `quaternion_corrections_active()`

---

## 11. Dense reference verification

Independent dense \(K\) / \(P-KHP\) / \(J_n\) vs production (same Euler→quat meas path):

| Metric | Value |
|-------:|
| \(\\max\\|P-P_{\mathrm{ref}}\\|\) | \(4.71\\times10^{-9}\) |
| \(\\|x-x_{\mathrm{ref}}\\|\) | \(4.36\\times10^{-9}\) |
| Unit norm / radial null | PASS |
| Landmark cross terms | Transformed via \(J_n\) |

---

## 12. Auxiliary measurement normalization results

| Path | Normalize wired | Test |
|------|-----------------|------|
| Altitude | Yes | Moves \(q\) via cross-cov; unit + radial null |
| External XY | Yes | Shared helper |
| Body speed | Yes | Shared helper |
| Range-to-base | Yes | Shared helper |
| Visual | Comment only | Not activated |
| Euler mode | No-op normalize | Index-0 unused remains 0 |

---

## 13. Repeated prediction/correction results

10 cycles: A3 `prediction_quat_nav_to_body_noise_driven(0.02)` + attitude update with small left increment — finite \(x,P\), \(\\|q\\|=1\).

---

## 14. Euler regression results

| Suite | Result |
|-------|--------|
| `test_prediction_jacobian_a1` | PASS |
| `test_jacobian_audit_a4` | PASS |
| `test_ekf_measurement_time_b2` | PASS |
| A2 / A3 quat suites | PASS |
| Full `ctest` LocalSLAM | **42/42 PASS** |

---

## 15. Operational readiness gate status

```
kQuaternionEstimationReady = false
```

Config validation still refuses quaternion mode. Test hook `test_enable_quaternion_correction_hooks()` locks session Quaternion for normalize/update tests only — does not open the gate or production dispatch.

---

## 16. Exact files created or modified

### Created (A4)

| File | Role |
|------|------|
| `src/localslam/src/ekf_quat_attitude.hpp` | Obs / \(H\) / \(R\) / normalize API |
| `src/localslam/src/ekf_quat_attitude.cpp` | Implementation |
| `src/localslam/test/test_quat_attitude_a4.cpp` | FD, NAM map, dense, aux, loop, gate |
| `docs/evidence/lslam-quat-a4/REPORT.md` | This report |
| `docs/evidence/lslam-quat-a4/tables/*` | Summary CSVs |
| `docs/evidence/lslam-quat-a4/logs/*` | Test / status logs |

### Modified (A4-focused)

| File | Change |
|------|--------|
| `ekf.hpp` / `ekf.cpp` | Update API, normalize hooks, test hooks |
| `ekf_attitude_update.cpp` | New update + session helpers |
| `ekf_altitude_update.cpp` | Post-corr normalize |
| `ekf_position_xy_update.cpp` | Post-corr normalize |
| `ekf_speed_update.cpp` | Post-corr normalize |
| `ekf_rangetobase_update.cpp` | Post-corr normalize |
| `ekf_visual_update.cpp` | Future-hook comment only |
| `CMakeLists.txt` | `ekf_quat_attitude.cpp` + gtest target |
| `docs/design/localslam-quaternion-attitude.md` | A4 observation / normalize |

### Pre-existing uncommitted (A2/A3; preserved)

`quaternion_math.*`, `attitude_representation.hpp`, `ekf_quat_prediction.*`, A2/A3 tests, related `ekf_prediction` / parameters / Jacobians edits.

NAM / VMT: **unchanged**.

---

## 17. Remaining limitations and decisions requiring approval

| Item | Status |
|------|--------|
| Visual quat \(H\) / normalize | Deferred to A5 — not implemented |
| Feature init under quat | Deferred |
| Production dispatch / open gate | Deferred; must stay closed until A5+ complete |
| Joseph vs \(P-KHP\) | Kept LS form by design — no approval needed |
| \(R_\theta\) Euler-\(\sigma\) reuse | Documented; acceptable for small inov; no retune |

No mandatory modeling decision is blocked awaiting user approval for A4 PASS.

---

## 18. Recommended scope for LSLAM-QUAT-A5

1. Quaternion visual observation Jacobians (\(\partial R/\partial q\)) without changing Euler visual math  
2. Post-visual normalize via shared helper  
3. Feature / anchor initialization under quaternion state layout  
4. Keep operational gate closed until init + visual + attitude + predict are jointly verified  
5. Optional: production dispatch wiring behind the readiness gate  

---

## Concise technical summary

1. **Obs:** \(z=2E(q_{\mathrm{meas}}^{\mathrm{aligned}}\otimes q_{\mathrm{ref}}^*)\), \(h(q_{\mathrm{prior}})=0\).  
2. **vs NAM:** right-relative product for nav→body; \(z_{\mathrm{NAM}}\\approx -z_{\mathrm{LS}}\).  
3. **Noise:** \(R_\theta=\\mathrm{diag}(\\sigma_{\\mathrm{att}}^2,\\sigma_{\\mathrm{att}}^2,\\sigma_{\\mathrm{yaw}}^2)\\) → \(R_{\\mathrm{obs}}=TR_\\theta T^\\top\); numerics unchanged.  
4. **\(H\) FD:** 20 cases, \(\\max\\|e\\|=1.22\\times10^{-10}\).  
5. **Equivalence:** conjugation map verified; wrong-order control fails.  
6. **Normalize:** dense ref \(\\sim4.7\\times10^{-9}\); radial null OK.  
7. **Aux:** alt/XY/speed/range normalize in quat hooks; Euler unchanged.  
8. **Euler suite:** 42/42 PASS.  
9. **Files:** `ekf_quat_attitude.*`, update/aux wiring, tests, design + this report.  
10. **Blockers for ops:** visual/init/gate still open work.  
11. **A5:** **GO** (visual/init), gate stays closed.
