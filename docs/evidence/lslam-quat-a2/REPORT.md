# LSLAM-QUAT-A2 — Attitude representation infrastructure and reusable quaternion mathematics

**Slice:** LSLAM-QUAT-A2  
**Modules:** LocalSLAM, `src/common/Transforms`  
**Predecessor:** LSLAM-QUAT-A1 (PASS), Euler baseline commit  
**Date:** 2026-12-24  
**Verdict:** **PASS**  
**Recommendation:** **GO** for LSLAM-QUAT-A3 (quaternion prediction \(f_d/F\)) under the kinematics note in §8  

> **Supersession (LSLAM-QUAT-A3):** User-accepted convention is **navigation-to-body** \(q\) with \(R(q)=\) `Euler_to_Ra2b` \(=R_{n2r}\) and prediction \(q^+=\mathrm{normalize}(\mathrm{Exp}(-\omega\Delta t)\otimes q)\). Section 8’s A3 kinematics note remains factually correct (\(R(q)\) matches \(M\); production uses \(R_{r2n}=M^\top\)); the body→nav *estimator* proposal from A1 is superseded — see [`lslam-quat-a3/REPORT.md`](../lslam-quat-a3/REPORT.md). This A2 report is preserved as historical evidence.  

**Design:** [`docs/design/localslam-quaternion-attitude.md`](../../design/localslam-quaternion-attitude.md)  
**Numerical summary:** [`tables/numerical_summary.csv`](tables/numerical_summary.csv)  
**NAM provenance:** [`tables/nam_reuse_provenance.csv`](tables/nam_reuse_provenance.csv)  
**Logs:** [`logs/`](logs/)

No commit / push in this slice. No quaternion prediction, measurement, or visual estimation implemented.

---

## 1. Executive summary and verdict

A2 establishes configuration, state-layout accessors, incomplete-mode protection, and a ROS-free common quaternion mathematics library adapted from verified NAM machinery — without activating quaternion estimation and without changing Euler prediction/measurement math.

| Gate | Result |
|------|--------|
| Euler default; existing YAML valid | PASS |
| Quaternion recognized but operationally refused | PASS |
| Robot dim 13; landmarks from 13 | PASS |
| Common quat utils independent of NAM package | PASS |
| Conventions vs NAM + LocalSLAM Euler DCM | PASS (with kinematics documentation) |
| Analytical Jacobians vs FD | PASS |
| Euler regression (full LocalSLAM suite) | **40/40 PASS** |
| NAM / VMT sources unchanged | PASS |
| No live quat predict/update | PASS |

**Verdict: PASS.**

---

## 2. Baseline commit and initial repository status

| Item | Value |
|------|-------|
| Baseline HEAD | `31b3721d13af01cd352a6c636f6fdd58e2da123a` |
| Message | Validate LocalSLAM Jacobians and establish Euler baseline for quaternion support |
| Branch | `main...origin/main` |
| Includes | LSLAM-OPT-A1/A4 Jacobian fixes + A1–A4/QUAT-A1 evidence |

See `initial_status.txt` (captured at slice start relative to working tree after edits).

---

## 3. Configuration implementation

- Parameter: `Attitude_representation` (string), default **`euler`**.
- Declared in `parameters.cpp`; member default `"euler"` in `parameters.hpp` so bare `parameters{}` fixtures remain valid.
- Existing YAML without the key remains valid (ROS declare default).
- `parse_attitude_representation` accepts only `euler` | `quaternion`; all other strings throw.
- `validate_attitude_representation_configuration` rejects quaternion while `kQuaternionEstimationReady == false` with an explicit diagnostic (no silent Euler fallback).
- `Prediction_model` semantics unchanged; validated independently as before.
- Representation locked for a session via `AttitudeRepresentationSession` at `system_init` / `system_init_c1_orientation`.

---

## 4. State layout and accessors

File: `src/localslam/src/attitude_representation.hpp`

| Index | Euler | Quaternion |
|------:|-------|------------|
| 0 | unused | \(q_w\) |
| 1–3 | \(\phi,\theta,\psi\) | \(q_x,q_y,q_z\) |
| 4–6 | \(\omega_b\) | \(\omega_b\) |
| 7–9 | \(p_n\) | \(p_n\) |
| 10–12 | \(v_b\) | \(v_b\) |
| 13+ | landmarks | unchanged |

Helpers: `euler_attitude`, `quaternion_attitude`, `body_angular_velocity`, `navigation_position`, `body_linear_velocity` (mutable Armadillo views; no allocation). Named `state_idx::*` constants for subsequent representation-dependent code. Existing Euler hard-indexing in production paths was **not** broadly replaced in this slice.

---

## 5. Common quaternion utility organization

| Path | Role |
|------|------|
| `src/common/Transforms/quaternion_math.hpp` | Public API (`namespace common`) |
| `src/common/Transforms/quaternion_math.cpp` | Implementation |
| Linked from | `localslam` `CMakeLists.txt` (+ dedicated gtests compile the `.cpp` directly) |

Properties: ROS-free; no LocalSLAM/NAM estimator types; no state-layout coupling; Armadillo only (matches existing Transforms/LocalSLAM). Other packages are unaffected unless they opt in to compile the new file (control still builds without it).

---

## 6. NAM reuse and provenance

NAM `src/nam/src/quaternion_math.*` and callers **unchanged**. Limited duplication accepted (A1/A2 decision).

See `tables/nam_reuse_provenance.csv`. Summary:

- Direct ports: multiply, conjugate, normalize, Exp/Log, \(J_n\), L/R multiply, Exp Jac, skew, \(R(q)\).
- From NAM `visual_jacobians`: \(\partial(R^\top v)/\partial q\).
- New companion: \(\partial(R v)/\partial q\).
- New: Shepperd `rotation_matrix_to_quaternion` (body→nav DCM → WXYZ); not a wrapper of `Ra2b_TO_Quat_a2b`.

Future NAM/VMT consolidation onto common is **out of scope**.

---

## 7. Quaternion mathematical conventions

| Topic | Contract |
|-------|----------|
| Storage | Scalar-first WXYZ |
| Algebra | Hamilton |
| \(R(q)\) | Body→nav/world: \(v_n = R(q) v_b\) |
| Composition | \(R(q_1\otimes q_2)=R(q_1)R(q_2)\); body increments via **right** \(\otimes\mathrm{Exp}\) |
| Exp | \(\phi\) axis-angle [rad]; half-angle; series for \(\|\phi\|<10^{-8}\) |
| Log | Positive-scalar hemisphere; \(\phi\approx 2r\) near identity; principal \(\|\phi\|\le\pi\) |
| Normalize failure | Returns false; **does not** substitute identity |
| Sign | \(q\) and \(-q\) same rotation; `quat_align_sign` only |

---

## 8. LocalSLAM frame compatibility verification

Test: `test_quat_frame_compat_a2` (PASS).

| Check | Result |
|-------|--------|
| Identity + ±90° principal axes: \(R(q)=\) `Euler_to_Ra2b` | max err \(3.3\times10^{-16}\) |
| Multirotor / fixed-wing / near pitch singularity / combined RPY | same |
| \(R(q)^\top =\) production `Rr2n` when \(q\) from \(M=\) `Euler_to_Ra2b` | PASS |
| Legacy `Ra2b_TO_Quat_a2b(M)` ↔ Shepperd on \(M\) | PASS (matches \(M\), not \(M^\top\)) |
| Right multiply body increment \(q\otimes\mathrm{Exp}\) ⇒ \(R_0 R_\delta\) | PASS |
| Sensor D map (pitch/yaw / body YZ flip) documented as boundary-only | PASS |
| Camera extrinsic \(R_{n2c}=R_{r2c}R_{n2r}\) with quat-matched \(R_{n2r}\) | PASS |

**Critical A3 note:** production labels \(M=\) `Euler_to_Ra2b` as `Rn2r` and uses `Rr2n=M.t()` for \(p+=R_{r2n}v_b\). Common/NAM \(R(q)\) matches **\(M\)**. Quaternion kinematics must reproduce the **production** \(R_{\mathrm{kin}}\) role (`Rr2n`), not only the mathematical body→nav label.

---

## 9. Analytical Jacobian verification

| Derivative | Domain | FD max \|err\| |
|------------|--------|----------------|
| \(J_n=\partial(q/\|q\|)/\partial q\) | ambient \(q\) | \(1.48\times10^{-10}\) |
| \(\partial\mathrm{Exp}/\partial\phi\) | ambient \(\phi\) (includes normalize) | \(6.89\times10^{-11}\) |
| \(\partial(R(q)v)/\partial q\) | ambient \(q\), internal normalize | \(7.15\times10^{-10}\) |
| \(\partial(R(q)^\top v)/\partial q\) | ambient \(q\), internal normalize | \(7.25\times10^{-10}\) |

Radial null \(J_n q \approx 0\) checked. Every derivative column covered via central differences. Tolerances: abs \(\sim10^{-8}\)–\(5\times10^{-8}\) class; observed errors far below.

---

## 10. Numerical test results and tolerances

| Suite | Tests | Result |
|-------|------:|--------|
| `test_common_quaternion_math` | 14 | PASS |
| `test_attitude_representation_a2` | 9 | PASS |
| `test_quat_frame_compat_a2` | 5 | PASS |
| `test_prediction_jacobian_a1` | 7 | PASS |
| `test_jacobian_audit_a4` | 7 | PASS |
| Full LocalSLAM CTest | **40** | **40/40 PASS** |

Exp/Log round-trip max \(2.48\times10^{-16}\). Logs under `logs/`.

---

## 11. Incomplete-mode protection

- `constexpr bool kQuaternionEstimationReady = false` in `attitude_representation.hpp` (single flip point for later slices).
- Parameter validation throws if `Attitude_representation=quaternion`.
- `system_init*` calls the same validation before Euler init; does **not** call legacy `init_quat_system_state` / `prediction_quat_noise_driven`.
- No silent fallback to Euler when quaternion is requested.

---

## 12. Legacy quaternion quarantine

| Symbol | Status |
|--------|--------|
| `prediction_quat_noise_driven` | Inactive; quarantine comment; not config-dispatched |
| `Jac_quat_noise_driven_model2` | Inactive companion |
| `Attitude_quat_Update` | Inactive; quarantine comment |
| `init_quat_system_state` | Unused; quarantine comment |
| `Speed_Update2` | Untouched (legacy) |

New config cannot reach these paths. Distinguishes: legacy inactive LS quat code vs `common::quaternion_math` vs future quaternion-mode EKF helpers.

---

## 13. Euler regression results

- Prediction / measurement / init mathematics files for the Euler path were not altered beyond quarantine comments and session lock hooks around init.
- A1 and A4 Jacobian tests PASS.
- Measurement-time / odometry / conversion suites included in the 40/40 run PASS.
- Process-noise and YAML noise defaults untouched.

---

## 14. Common-library consumer verification

| Consumer | Result |
|----------|--------|
| `localslam` build | PASS |
| `control` build (does not compile new quat sources) | PASS |
| NAM / VMT tree diff | **empty** (unchanged) |
| `globalslam` | Not re-run (prior env GTSAM gap); no `vision.cpp` change this slice |

---

## 15. Exact files created or modified

**Created**

- `src/common/Transforms/quaternion_math.hpp`
- `src/common/Transforms/quaternion_math.cpp`
- `src/localslam/src/attitude_representation.hpp`
- `src/localslam/test/test_common_quaternion_math.cpp`
- `src/localslam/test/test_attitude_representation_a2.cpp`
- `src/localslam/test/test_quat_frame_compat_a2.cpp`
- `docs/evidence/lslam-quat-a2/**` (this report + tables/logs)
- `docs/design/localslam-quaternion-attitude.md` (updated)

**Modified**

- `src/localslam/CMakeLists.txt`
- `src/localslam/src/parameters.hpp`, `parameters.cpp`
- `src/localslam/src/ekf.hpp`, `ekf.cpp`
- `src/localslam/src/ekf_prediction.cpp` (quarantine comment only)
- `src/localslam/src/ekf_attitude_update.cpp` (quarantine comment only)

---

## 16. Remaining limitations

- Quaternion estimation not operational (`kQuaternionEstimationReady=false`).
- No quaternion \(f_d/F\), attitude update, visual/init \(\partial R/\partial q\) wiring, or cov-normalize.
- Production `Rr2n` vs mathematical \(R(q)\) relationship must be resolved carefully in A3.
- NAM/VMT not migrated onto common (intentional).
- Legacy LS quat code retained (intentional).

---

## 17. Recommended scope for LSLAM-QUAT-A3

1. Implement quaternion discrete prediction \(q\otimes\mathrm{Exp}(\omega\Delta t)\) with prior-\(F\) (A1) and Tau / \(U=(\sigma\Delta t)^2\) retained.
2. Define \(R_{\mathrm{kin}}(q)\) to match production `Rr2n` kinematics; FD \(F\) including \(F_{pq}\) for body \(v\).
3. Fold \(J_n\) into \(F_{qq}\)/\(F_{q\omega}\); do not double cov-normalize after predict.
4. Keep readiness gate closed until attitude + visual/init slices also land (or extend gate checklist).
5. Still do not revive legacy `prediction_quat_noise_driven`.

---

## Technical summary

1. **Infrastructure:** config + readiness gate + session lock + state accessors + common quat math + legacy quarantine.  
2. **Reused NAM functions:** algebra, Exp/Log/\(J_n\)/L/R/Exp Jac, \(R(q)\), \(R^\top v\) Jac (duplicated into common).  
3. **Common organization:** `src/common/Transforms/quaternion_math` under `namespace common`.  
4. **Convention verification:** WXYZ Hamilton body→nav math matches `Euler_to_Ra2b`; production uses `Rr2n=M.t()` for \(p\)-update — documented for A3.  
5. **FD Jacobians:** all introduced analytics PASS (\(\sim10^{-10}\) class errors).  
6. **Config/layout tests:** 9/9 PASS (default Euler; quaternion refused; indices; session lock).  
7. **Euler regression:** LocalSLAM **40/40** PASS; A1/A4 PASS; control build OK; NAM/VMT untouched.  
8. **Files:** listed in §15.  
9. **Blockers:** none for A2 acceptance; A3 must handle \(R_{\mathrm{kin}}\) carefully.  
10. **GO/NO-GO for A3:** **GO** for quaternion prediction implementation under §17.
