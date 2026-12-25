# LSLAM-QUAT-A3 — Quaternion prediction and augmented covariance propagation

**Slice:** LSLAM-QUAT-A3  
**Module:** LocalSLAM  
**Predecessor:** LSLAM-QUAT-A2 (PASS)  
**Euler baseline:** `31b3721d13af01cd352a6c636f6fdd58e2da123a`  
**Date:** 2026-12-24  
**Verdict:** **PASS**  
**Recommendation:** **GO** for LSLAM-QUAT-A4 (attitude measurement), gate remains closed  

**Design:** [`docs/design/localslam-quaternion-attitude.md`](../../design/localslam-quaternion-attitude.md)  
**Tables:** [`tables/numerical_summary.csv`](tables/numerical_summary.csv)  
**Logs:** [`logs/`](logs/)

Operational quaternion mode **disabled** (`kQuaternionEstimationReady=false`). No commit/push.

---

## 1. Executive summary and verdict

Implemented verified nav→body quaternion nominal prediction, analytical discrete \(F\) (prior-state, A1), and block augmented covariance propagation — adapted from NAM algebra to LocalSLAM’s existing \(R_{n2r}\) convention.

| Gate | Result |
|------|--------|
| Nav→body convention established | PASS |
| \(\dot R_{n2r}=-[\\omega]_\\times R_{n2r}\) verified | PASS |
| Physical Euler↔quat equivalence (pos/damp exact; \(R\) converges in \(\Delta t\)) | PASS |
| Complete 13-col \(F\) vs FD | PASS (\(\max\\|e\\|\sim7.6\\times10^{-10}\)) |
| Process noise \(U=(\\sigma\\Delta t)^2\) preserved | PASS |
| Dense aug-\(P\) reference | PASS (exact match) |
| \(J_n\) in \(F\); no post-predict cov-normalize | PASS |
| Radial null \(F_{qq}q\\), \(P_{qq}q^+\) | PASS |
| Euler path + full suite unchanged | **41/41 PASS** |
| Gate closed; NAM/VMT untouched | PASS |

**Verdict: PASS.**

---

## 2. Initial repository status

| Item | Value |
|------|-------|
| HEAD | `31b3721` (Euler Jacobian baseline) |
| Pre-existing WT | A2 infrastructure (uncommitted) |
| This slice | Prediction + Jac + cov + tests + design/evidence |

See `initial_status.txt`.

---

## 3. Accepted convention decision

**Supersedes A1 body→nav / right-\(\\otimes\\mathrm{Exp}(+\\omega\\Delta t)\\) proposal.**

| Topic | Decision |
|-------|----------|
| Internal \(q\) | Navigation → body |
| \(R(q)\) | `rotation_matrix_body_to_nav(q)` math = `Euler_to_Ra2b` = production \(R_{n2r}\) |
| \(R_{r2n}\) | \(R(q)^\\top\) |
| Propagation | \(q^+=\\mathrm{normalize}(\\mathrm{Exp}(-\\omega_b\\Delta t)\\otimes q)\) |
| Common math | Unchanged / frame-agnostic |

A2 historical evidence that \(R(q)\) matches `Euler_to_Ra2b` remains valid; only the **estimator** frame label and multiply side are updated. See `tables/convention_supersession.csv`.

---

## 4. Physical kinematic convention verification

Independent FD of existing Euler rotation + \(R_{b2e}\\omega\) rates:

\[
\\frac{d R_{n2r}}{dt} \\approx -[\\omega_b]_\\times R_{n2r}
\]

| Metric | Value |
|--------|------:|
| max \(\\|dR_{\\mathrm{num}}-(-[\\omega]_\\times R)\\|\) | \(5.4\\times10^{-10}\) |
| wrong-sign \(\\|dR-[\\omega]_\\times R\\|\) | \(\\sim1\) (detectable) |
| finite-step \(\\mathrm{Exp}(-\\omega\\Delta t)\\otimes q\) vs Euler \(R\) @ \(10^{-4}\\,\\mathrm{s}\) | \(\\sim10^{-9}\) |

Wrong multiply order / \(+\\omega\) Exp rejected by dedicated negative-control tests.

---

## 5. Implemented nominal prediction

`localslam::quat_nav_to_body_nominal_transition` / `EKF::prediction_quat_nav_to_body_noise_driven`:

- \(\\delta q=\\mathrm{Exp}(-\\omega\\Delta t)\), \(q_{\\mathrm{raw}}=\\delta q\\otimes q\), \(q^+=\\mathrm{normalize}(q_{\\mathrm{raw}})\)
- \(\\omega,v\) Tau damping (same discretization as Euler)
- \(p^+=p+R(q)^\\top v\\,\\Delta t\)
- Landmarks copied unchanged
- Invalid / near-zero \(q\): return false; **no** identity substitution

Not dispatched from `propagate_physical_interval` (Euler-only while gate closed). Test hook: `test_invoke_quat_nav_to_body_prediction`.

---

## 6. Complete analytical Jacobian derivation

At prior \(x\), with \(q_{\\mathrm{raw}}=\\delta q\\otimes q\), \(J_n=J_{\\mathrm{norm}}(q_{\\mathrm{raw}})\):

| Block | Expression |
|-------|------------|
| \(F_{qq}\) | \(J_n\\,L(\\delta q)\) |
| \(F_{q\\omega}\) | \(-\\Delta t\\,J_n\\,R_{\\mathrm{mult}}(q)\\,J_{\\mathrm{Exp}}(-\\omega\\Delta t)\) |
| \(F_{\\omega\\omega}\) | \((1-\\Delta t/\\tau_r)I\) |
| \(F_{pp}\) | \(I\) |
| \(F_{pq}\) | \(\\Delta t\\,\\partial(R^\\top v)/\\partial q\) (A2 ambient Jac) |
| \(F_{pv}\) | \(\\Delta t\\,R(q)^\\top\) |
| \(F_{vv}\) | \((1-\\Delta t/\\tau_p)I\) |
| \(J_{fu}\) | \(I\) into \(\\omega\) (cols 0:2) and \(v\) (cols 3:5) |

Independently cross-checked against left/right multiply identities before coding. Differentiates the exact nominal (including final normalize). No duplicate \(J_n\) after predict.

---

## 7. NAM-derived machinery and LocalSLAM adaptations

| NAM | LocalSLAM A3 |
|-----|----------------|
| \(q\\otimes\\mathrm{Exp}(+\\omega\\Delta t)\) (body→world) | \(\\mathrm{Exp}(-\\omega\\Delta t)\\otimes q\) (nav→body) |
| \(F_{qq}=J_n R_{\\mathrm{mult}}(\\delta q)\) | \(F_{qq}=J_n L(\\delta q)\) |
| \(F_{q\\omega}\\propto L(q)J_{\\mathrm{Exp}}\) | \(F_{q\\omega}\\propto -\\Delta t\\,R_{\\mathrm{mult}}(q)J_{\\mathrm{Exp}}\) |
| \(p\\) via \(v_W\) | \(p\\) via \(R^\\top v_b\) + \(F_{pq}\) |
| \(G Q_n G^\\top\) | Retained LS \(J_{fu}U J_{fu}^\\top\) |

NAM sources **unchanged**.

---

## 8. Numerical derivative verification

| Item | Value |
|------|------:|
| Cases | 17 (fixtures + 12 random) |
| Columns | 13 each |
| max abs \(\\|F_{\\mathrm{an}}-F_{\\mathrm{fd}}\\|\) | \(7.65\\times10^{-10}\) |
| \(F_{qq}\) / \(F_{q\\omega}\) / \(F_{pq}\) block max | \(1.4\\times10^{-10}\) / \(8.3\\times10^{-11}\) / \(4.5\\times10^{-10}\) |
| Ambient \(q\) FD + sign-align on output | used |
| Predicted-state Jac negative control | differs as expected |

Tolerance class: abs \(5\\times10^{-6}\) (observed \(\\ll\)).

---

## 9. Euler–quaternion physical equivalence

| Quantity | Result |
|----------|--------|
| Prior \(R_{n2r}\), \(R_{r2n}\) match | PASS |
| Position increment (any \(\\Delta t\)) | exact (\(0\) err) |
| \(\\omega,v\) damping | exact |
| Noise injection slots | identical |
| Attitude \(R\) discrepancy @ \(10^{-4}\\,\\mathrm{s}\) | \(\\max\\sim3.9\\times10^{-10}\) |
| Smaller \(\\Delta t\) ⇒ tighter \(R\) agreement | PASS (non-singularity cases) |
| Wrong order / \(+\\omega\) detectable | PASS |

Exact finite-step attitude equality **not** required (different integrators).

---

## 10. Process-noise preservation

\(U=\\mathrm{blkdiag}((\\sigma_w\\Delta t)^2 I_3,(\\sigma_a\\Delta t)^2 I_3)\); defaults \(\\sigma_w,\\sigma_a,\\tau\) unchanged. No quat/position process-noise blocks. A3a frequency dependence remains an accepted limitation.

---

## 11. Augmented covariance reference verification

Dense \(F_{\\mathrm{aug}}=\\mathrm{blkdiag}(F_{rr},I_m)\), \(P_{\\mathrm{ref}}=F_{\\mathrm{aug}}P F_{\\mathrm{aug}}^\\top+Q_{\\mathrm{aug}}\) vs production blocks:

| Check | Result |
|-------|--------|
| \(\\|P-P_{\\mathrm{ref}}\\|\) | \(0\) (within print precision) |
| Symmetry | PASS |
| \(P_{mm}\) unchanged | PASS |
| Cross \(P_{rm}=F_{rr}P_{rm}\) | PASS |
| 0 / 2 landmarks; repeated 20 steps finite | PASS |
| \(\\pm q\) with consistent \(P\) sign map | PASS |

---

## 12. Quaternion normalization and radial-null

- Unit norm after predict; invalid input refused
- \(F_{qq} q_{\\mathrm{prior}}\\approx0\); \(P_{qq}^+ q^+\\approx0\) (no quat process noise)
- No artificial radial regularization

---

## 13. Repeated prediction and substepping

Repeated quat predict remains finite/unit. Production `Pred_dt_max` substepping path still Euler-only (gate closed). Substep partition invariance **not** required (A3a).

---

## 14. Integration architecture

- Free functions in `ekf_quat_prediction.*` (testable without ROS)
- EKF method applies mean + block \(P\) like Euler
- Legacy `prediction_quat_noise_driven` remains quarantined
- Distinct name: `prediction_quat_nav_to_body_noise_driven`

---

## 15. Euler regression results

LocalSLAM CTest **41/41 PASS** (incl. A1, A4, A2 suites, measurement-time). Euler prediction mathematics untouched aside from adding the parallel quat path. Parameter defaults unchanged.

---

## 16. Operational readiness gate status

`kQuaternionEstimationReady == false`. Selecting `Attitude_representation=quaternion` still throws. No measurement/visual/init → mode must stay closed.

---

## 17. Exact files created or modified

**Created:** `ekf_quat_prediction.{hpp,cpp}`, `test_quat_prediction_a3.cpp`, `docs/evidence/lslam-quat-a3/**`  

**Modified:** `ekf.hpp/cpp`, `ekf_prediction.cpp`, `CMakeLists.txt`, `docs/design/localslam-quaternion-attitude.md`, A2 frame-compat test comments  

**Also present (A2 WT):** common `quaternion_math.*`, `attitude_representation.hpp`, A2 tests/params  

**Unchanged:** `src/nam/**`, `src/vmt/**`, Euler Jac/prediction bodies, noise YAML defaults

---

## 18. Remaining limitations and blockers

- No quat attitude / visual / init → gate stays closed
- Not wired into `propagate_physical_interval`
- Full trajectory smoke unauthorized

No blockers for A4 attitude-measurement work.

---

## 19. Recommended scope for LSLAM-QUAT-A4

1. Relative 3-vector attitude observation (NAM pattern) with sign align + Joseph  
2. Map existing \(\\sigma_{\\mathrm{att}}\) into \(R_\\theta\) (document; no retune)  
3. Post-update cov-normalize on robot↔landmark blocks  
4. Keep prediction from A3; keep gate closed until visual/init follow  

---

## Technical summary

1. **Prediction:** \(q^+=\\mathrm{norm}(\\mathrm{Exp}(-\\omega\\Delta t)\\otimes q)\), \(p^+=p+R(q)^\\top v\\Delta t\), Tau damping.  
2. **Conventions:** Nav→body; \(\\dot R_{n2r}=-[\\omega]_\\times R_{n2r}\) verified.  
3. **NAM adapt:** left \(L(\\delta q)\) / \(-\\omega\) Exp vs NAM right / \(+\\omega\); LS body-\(v\) \(F_{pq}\).  
4. **Jac FD:** 17 cases; max abs \(7.6\\times10^{-10}\).  
5. **Equivalence:** pos/damp exact; \(R\) err \(\\sim10^{-10}\) at small \(\\Delta t\).  
6. **Aug \(P\):** dense reference match; landmarks static.  
7. **Normalize:** unit \(q\); radial nulls verified; no identity fallback.  
8. **Euler regression:** **41/41 PASS**.  
9. **Files:** §17.  
10. **Blockers:** none for A4.  
11. **GO/NO-GO A4:** **GO** (attitude measurement); keep operational mode disabled.
