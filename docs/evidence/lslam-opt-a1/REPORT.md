# LSLAM-OPT-A1 — Discrete prediction Jacobian audit

**Slice:** LSLAM-OPT-A1  
**Module:** LocalSLAM (`src/localslam`)  
**Date:** 2026-12-24  
**Verdict:** **PASS**  
**Recommendation:** **GO** for controlled trajectory-level benchmarking (mathematical gates only; no trajectory accuracy claim from this slice)

---

## 1. Executive summary

Production UAV prediction (`Prediction_model == "noise_driven"` → `prediction_euler_noise_driven`) had two confirmed discrete-Jacobian defects matching the historical NAM-A1 findings:

1. **Evaluation point:** `Jac_euler_noise_driven_model` was called on the **already propagated** robot state, not the prior.
2. **Discrete terms:** Euler and position blocks were assembled as continuous \(\partial f/\partial x\) (missing \(\mathrm{I}\) and \(\Delta t\)); \(F_{pp}\) was zero instead of \(\mathrm{I}\). Rate/velocity damping blocks were already discrete.

Both defects are corrected surgically. Central finite differences of the production nominal step now match the analytic \(F\) (worst absolute entry \(2.06\times10^{-8}\), \(N=90\) cases, tol \(5\times10^{-6}\)). Augmented covariance propagation matches an independent dense reference. All LocalSLAM gtests pass (36/36), including measurement-time and visual-Jacobian regressions.

Nominal mean trajectories for identical priors/inputs are unchanged.

---

## 2. Initial repository status

| Item | Value |
|------|-------|
| HEAD | `af48a7a101348ecacf892056319d1040fd1884b8` |
| Message | Complete independent VMT marker tracking and ROS processing control |
| Evidence | `docs/evidence/lslam-opt-a1/initial_status.txt` |

Working tree at start contained only this slice’s LocalSLAM edits once work began; unrelated modules were not touched.

---

## 3. Actual discrete prediction model

### 3.1 State layout (13 robot + \(3N\) landmarks)

| Index | Symbol | Meaning | Units / frame |
|------:|--------|---------|---------------|
| 0 | — | Unused compatibility slot | — |
| 1:3 | \(e=(\phi,\theta,\psi)\) | Roll, pitch, yaw | rad; nav←body Euler |
| 4:6 | \(\omega_b\) | Body angular rates | rad/s |
| 7:9 | \(p_n\) | Position | m; navigation frame |
| 10:12 | \(v_b\) | Body linear velocity | m/s |
| 13+ | \(m_i\) | Static XYZ landmarks | m; navigation |

### 3.2 Production path

- Active model: **`noise_driven`** only on the timestamp-driven regular cycle (`docs/contracts/localslam_timing.md`).
- Entry: `EKF::propagate_physical_interval` → substeps \(\le\) `Pred_dt_max` → `prediction_euler_noise_driven(delta_t)`.
- Legacy `odometry_vw_robot` / `differential_robot` / quaternion predictors are **not** production UAV paths (retained, marked NEEDS TIMING UPDATE).

### 3.3 Nominal discrete transition \(x^+=f_d(x,\Delta t)\)

With prior Euler \(e\), rates \(\omega\), body velocity \(v\), and damping \(k_r=1/\mathrm{Tau}_r\), \(k_p=1/\mathrm{Tau}_p\):

\[
\begin{aligned}
e^+ &= e + R_{b2e}(e)\,\omega\,\Delta t \\
\omega^+ &= (1 - k_r\Delta t)\,\omega \\
p^+ &= p + R_{r2n}(e)\,v\,\Delta t \\
v^+ &= (1 - k_p\Delta t)\,v
\end{aligned}
\]

- \(R_{b2e}\) is the body-rate → Euler-rate map (functions of \(\phi,\theta\) only).
- \(R_{r2n}=R_{n2r}^\top\) from `Euler_to_Ra2b_colum_major` at the **prior** Euler.
- No angle wrap/normalization in the prediction step.
- Landmarks unchanged.

### 3.4 Process noise / covariance

\[
U=\mathrm{blkdiag}\bigl((\sigma_w\Delta t)^2 I_3,\,(\sigma_a\Delta t)^2 I_3\bigr),\quad
Q_{rr}=J_{fu}\,U\,J_{fu}^\top
\]

with \(J_{fu}\) selecting rate and velocity slots (state-independent). Block update:

\[
P_{rr}^+=F_{rr}P_{rr}F_{rr}^\top+Q_{rr},\quad
P_{rm}^+=F_{rr}P_{rm},\quad
P_{mm}^+=P_{mm}.
\]

---

## 4. Analytical Jacobian derivation

For \(x^+=f_d(x_{\mathrm{prior}},\Delta t)\),

\[
\begin{aligned}
F_{ee}&=I_3+\Delta t\,\partial(R_{b2e}\omega)/\partial e,&
F_{e\omega}&=\Delta t\,R_{b2e},&
F_{\omega\omega}&=(1-k_r\Delta t)I_3,\\
F_{pp}&=I_3,&
F_{pe}&=\Delta t\,\partial(R_{r2n}v)/\partial e,&
F_{pv}&=\Delta t\,R_{r2n},&
F_{vv}&=(1-k_p\Delta t)I_3.
\end{aligned}
\]

All other robot–robot blocks are zero. Index 0 row/column remain zero.  
**Not** generally \(I+\Delta t A\) for the full 13-vector (damping and identities already encode the discrete map); the Euler/position coupling terms are exactly \(I+\Delta t\cdot(\cdot)\) from the implemented Euler step.

---

## 5. Confirmed and rejected historical findings

| Finding (NAM-A1) | Status | Notes |
|------------------|--------|-------|
| Jacobian evaluated after state advance | **Confirmed** | Pre-fix `prediction_euler_noise_driven` mutated \(x\) then called Jac |
| Missing \(\mathrm{I}\) / \(\Delta t\) on Euler & position blocks; \(F_{pp}=0\) | **Confirmed** | Pre-fix `Jac_euler_noise_driven_model` |
| Rate/velocity damping already discrete | Present pre-fix | Unchanged convention |
| Process-noise \(J_{fu}\) wrong | **Rejected** | State-independent; matches \(U\) injection |
| Landmark block update structure wrong | **Rejected** | \(P_{rm}\leftarrow F P_{rm}\), \(P_{mm}\) static already correct |
| Production motion model itself wrong | **Rejected** | Nominal \(f_d\) left unchanged |

---

## 6. Exact defects and root causes

### Defect A — wrong evaluation state

- **File:** `src/localslam/src/ekf_prediction.cpp` (`prediction_euler_noise_driven`)
- **Pre-fix:** mutate \(x\) using prior Euler, then `Jac_euler_noise_driven_model(x, …)` on **predicted** \(x\).
- **Expected:** \(F=\partial f_d/\partial x_{\mathrm{prior}}\) at the same \((e,\omega,v)\) used in the nominal step.

### Defect B — continuous / incomplete discrete assembly

- **File:** `src/localslam/src/ekf_Jacobians.cpp` (`Jac_euler_noise_driven_model`)
- **Pre-fix (examples):**  
  \(F_{ee}\leftarrow \partial(R_{b2e}\omega)/\partial e\) (no \(I\), no \(\Delta t\));  
  \(F_{e\omega}\leftarrow R_{b2e}\) (no \(\Delta t\));  
  \(F_{pe}\leftarrow \partial(R_{r2n}v)/\partial e\); \(F_{pv}\leftarrow R_{r2n}\); **no \(F_{pp}=I\)**.
- **Expected:** expressions in §4.

Hybrid inconsistency: \(\omega\)/\(v\) blocks already used \((1-k\Delta t)I\) while attitude/position blocks did not.

---

## 7. Pre-fix numerical evidence

Standalone campaign (`pre_fix_fd_audit.cpp` / `run_pre_fix_standalone.cpp`), results in `pre_fix_fd_results.txt`:

| Metric | Value |
|--------|------:|
| Cases | 114 |
| FD vs correct analytic fail | **0** (worst \(2.06\times10^{-8}\)) |
| Broken Jac @ prior fail | **114** (worst \(\approx 15\)) |
| Broken Jac @ predicted fail | **114** (worst \(\approx 15\)) |
| Tol | \(5\times10^{-6}\) |

Detail (combined motion, \(\Delta t=0.02\)): \(F_{pp}\) analytic diag \(=1\), broken \(=0\); \(F_{e\omega}(0,0)\) analytic \(=0.02\), broken \(=1\).

Perturbation scales \(0.1\times\)–\(10\times\) kept FD↔analytic \(\le 2\times10^{-8}\).

---

## 8. Production changes and rationale

| File | Change |
|------|--------|
| `ekf_Jacobians.cpp` | Discrete \(F\) per §4; comment documents prior-state requirement; \(J_{fu}\) unchanged |
| `ekf_prediction.cpp` | Snapshot `x_prior = x.subvec(0,12)`; nominal step uses prior Euler; Jac on prior; \(P\) update restored |
| `ekf.hpp` / `ekf.cpp` | Test hooks: `test_assign_full_state`, `test_copy_full_state` (plus existing robot-state / invoke hooks) |
| `test/test_prediction_jacobian_a1.cpp` | FD campaign, legacy-defect detection, dense cov reference |
| `CMakeLists.txt` | Register `test_prediction_jacobian_a1` |

**Not changed:** motion model, noise parameters, measurement-time architecture, visual Jacobians, configs/defaults, NAM/VMT/GlobalSLAM.

---

## 9. Post-fix numerical evidence

Production gtest `PredictionJacobianA1.FdMatchesProductionAcrossCases`:

| Metric | Value |
|--------|------:|
| Cases | 90 (states × \(\{\Delta t\}\) × \(\{\mathrm{Tau}_p\}\)) |
| Worst \(\|F_{\mathrm{FD}}-F_{\mathrm{prod}}\|_\infty\) | \(2.060570\times10^{-8}\) |
| Tol | \(5\times10^{-6}\) |
| Legacy broken Jac vs FD | Fail by design (\(\gt 0.1\)) — regression detects original defect |
| \(\Delta t\to 0\) | \(F\) → block identity on indices 1–12 |
| Nominal mean | Matches independent discrete step to \(10^{-14}\) |

Artifacts: `post_fix_gtest.txt`, `post_fix_gtest.xml`.

---

## 10. Covariance propagation verification

`PredictionJacobianA1.AugmentedCovarianceMatchesDenseReference`:

- Dense reference: \(P^+=F_{\mathrm{aug}} P F_{\mathrm{aug}}^\top + GQG\) with \(F_{\mathrm{aug}}=\mathrm{blkdiag}(F_{rr},I_{3N})\), \(GQG\) only on rate/vel diagonals matching \(J_{fu}UJ_{fu}^\top\).
- Landmark counts \(N\in\{0,1,3\}\); PSD priors with nonzero \(P_{rm}\).
- Max \(|P_{\mathrm{prod}}-P_{\mathrm{ref}}| < 10^{-9}\); symmetry/PSD within \(10^{-9}\); \(P_{mm}\) unchanged.
- Repeated/substepped intervals remain finite and PSD (`RepeatedPropagationComposition`).

---

## 11. Build and regression results

| Gate | Result |
|------|--------|
| `colcon build --packages-select localslam` | Success (`build_localslam.txt`) |
| `test_prediction_jacobian_a1` | 7/7 PASS |
| `test_prediction_b2_math`, `test_ekf_measurement_time_b2`, `test_prediction_config` | PASS |
| `test_visual_jacobian_attitude_coupling_a2` | PASS (prior visual Jac corrections preserved) |
| Full LocalSLAM gtest suite | **36/36 PASS** (`localslam_full_tests.txt`) |

Public interfaces and configuration defaults unchanged.

---

## 12. Files created or modified

**Modified**

- `src/localslam/src/ekf_Jacobians.cpp`
- `src/localslam/src/ekf_prediction.cpp`
- `src/localslam/src/ekf.hpp`
- `src/localslam/src/ekf.cpp`
- `src/localslam/CMakeLists.txt`

**Created**

- `src/localslam/test/test_prediction_jacobian_a1.cpp`
- `docs/evidence/lslam-opt-a1/*` (this report + numerical artifacts)

---

## 13. Remaining concerns / deferred

1. **Legacy predictors:** `prediction_euler_odometry_vw_robot` still calls `Jac_euler_noise_driven_model` **after** mutating state, and its nominal map overwrites rates/velocities from odometry (not the free-motion \(f_d\)). Out of UAV production scope; still inconsistent if that path is revived.
2. **`differential_robot` / quaternion** models: not audited in this slice.
3. **Euler singularity** near \(\theta\to\pm\pi/2\): unchanged operating constraint.
4. **Trajectory accuracy:** mathematical consistency ≠ claimed flight/replay improvement; deferred to controlled benchmarks.
5. No process/measurement noise retuning.

---

## 14. GO / NO-GO

**GO** for controlled trajectory-level benchmarking of LocalSLAM with the corrected discrete prediction Jacobian.

**PASS** against §11 acceptance criteria: documented model, prior-state discrete \(F\), FD verification, dense covariance agreement, defects corrected + regression-covered, LocalSLAM/timing/visual Jac tests green, no unrelated behavior/config changes.

---

## Concise technical summary

- **Defects:** Jac at predicted state; missing \(I\)/\(\Delta t\) on Euler/position discrete blocks (\(F_{pp}=0\)).
- **Before:** FD vs broken Jac failed 114/114 (worst \(\sim 15\)); FD vs correct analytic OK (\(2\times10^{-8}\)).
- **After:** FD vs production worst \(2.06\times10^{-8}\) (90 cases); cov dense ref max err \(<10^{-9}\); 36/36 LocalSLAM tests PASS.
- **Files:** `ekf_Jacobians.cpp`, `ekf_prediction.cpp`, `ekf.hpp/cpp`, `CMakeLists.txt`, `test_prediction_jacobian_a1.cpp`, evidence under `docs/evidence/lslam-opt-a1/`.
- **Blockers:** none for math gates; trajectory benchmarking still required for performance claims. No commit/push performed.
