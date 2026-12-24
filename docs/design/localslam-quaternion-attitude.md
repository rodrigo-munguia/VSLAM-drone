# LocalSLAM optional quaternion attitude — DRAFT

**Status:** DRAFT — pending user review  
**Slice:** LSLAM-QUAT-A1 (audit / design only; no production implementation)  
**Evidence:** [`docs/evidence/lslam-quat-a1/REPORT.md`](../evidence/lslam-quat-a1/REPORT.md)

## Goal

Add an **opt-in** direct-state EKF attitude representation `Attitude_representation: quaternion` while keeping **Euler as the default** and preserving LSLAM-OPT-A1/A4 corrections, body-velocity motion, measurement-time prediction, and the simple \((\sigma\Delta t)^2\) process-noise path.

## Recommended state (13 + 3N)

| Index | Euler (default) | Quaternion mode |
|------:|-----------------|-----------------|
| 0 | unused | \(q_w\) |
| 1–3 | \(\phi,\theta,\psi\) | \(q_x,q_y,q_z\) |
| 4–6 | \(\omega_b\) | \(\omega_b\) |
| 7–9 | \(p_n\) | \(p_n\) |
| 10–12 | \(v_b\) | \(v_b\) |
| 13+ | landmarks XYZ | unchanged |

Same dimension and landmark indexing. Representation fixed for a session.

## Quaternion convention

Align with verified **NAM**:

- Scalar-first Hamilton \([q_w,q_x,q_y,q_z]\).
- Active body→nav: \(v_n = R(q)\,v_b\) (same role as production \(R_{r2n}\)).
- Right composition: \(q^+ = \mathrm{normalize}\bigl(q \otimes \mathrm{Exp}(\omega_b\,\Delta t)\bigr)\).
- Sign: no global canonicalization; align measurement to predicted hemisphere.

Internal LocalSLAM / ROS frame maps (\(D\), AHRS) remain at the **sensor and publish** boundary — do not change NAM math to match legacy Euler internals.

## Nominal discrete prediction (quaternion mode)

Preserve LocalSLAM motion assumptions (not NAM’s \(v_W\) / \(\lambda\) integrals):

\[
\begin{aligned}
q^+ &= \mathrm{normalize}\bigl(q \otimes \mathrm{Exp}(\omega_b\Delta t)\bigr) \\
\omega^+ &= (1 - \Delta t/\tau_r)\,\omega_b \\
p^+ &= p + R(q)\,v_b\,\Delta t \\
v^+ &= (1 - \Delta t/\tau_p)\,v_b
\end{aligned}
\]

- Evaluate discrete \(F=\partial f_d/\partial x\) at the **prior** (A1 rule).
- Process noise: existing \(U=(\sigma\Delta t)^2\) via \(J_{fu}\) on \(\omega,v\) (A3a).
- Include \(J_n\) in \(F_{qq}\), \(F_{q\omega}\) so prediction does **not** double-apply cov-normalize.
- After attitude / visual / Joseph updates that can move \(q\): apply block cov-normalize (NAM pattern).

**Do not** revive `prediction_quat_noise_driven` (nav-velocity \(p+=v\Delta t\), Jac after propagate).

## Attitude measurement

Prefer NAM-style **3-vector relative quaternion observation** with local body angular \(R_\theta\), sign alignment, Joseph update, then cov-normalize.

Do **not** assign `Sigma_att_update` directly to four quaternion diagonals (legacy `Attitude_quat_Update`).

Document the mapping from existing Euler-axis sigmas → \(R_\theta\) without retuning values in A1.

## Visual / init Jacobians

Keep projection + A4 Distort@undistorted shared. Replace Euler \(\partial R/\partial e\) with quaternion \(\partial R/\partial q\) (NAM `rotated_vector_quaternion_jacobian` pattern). Preserve A4 delayed-init `by_P` geometry. No Euler detour as the primary visual Jacobian.

## Configuration

```yaml
Attitude_representation: euler   # default; or quaternion
```

- Selected before init; fixed for the session.
- Invalid values → hard reject.
- Quaternion mode must not become reachable until prediction + attitude + visual + init paths exist (feature-complete gate).

## Integration shape

- Small representation-dependent helpers inside LocalSLAM EKF (predict \(f_d/F\), attitude update, visual/init \(\partial R/\partial q\)).
- Shared representation-independent: landmark indexing, alt/XY/range/speed \(H\), timing, augmentation Schur, delete feats.
- Generic quat algebra: **copy or lift NAM `quaternion_math` (+ cov normalize) into `src/common`** — **no** LocalSLAM→NAM package dependency.
- Retire legacy LS quat predictor/update from any production call path.

## Out of scope for implementation (this draft)

- Error-state EKF.
- NAM process-noise \(G Q_n G^T\) transplant.
- Parameter tuning.
- Runtime switching Euler ↔ quaternion.

## First implementation slice (proposed A2)

Config + state accessors + shared quat utilities + dead-code quarantine of legacy LS quat entry points — **no live quaternion predict/update yet**.
