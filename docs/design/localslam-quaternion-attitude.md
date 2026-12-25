# LocalSLAM quaternion attitude representation

**Status:** Closed (LSLAM-QUAT-A1…A8 + CLOSE). Quaternion is the **production default**; Euler remains a supported explicit alternative.
**Slices:** A1 → A2 → A3 → A4 → A5 → A6 → A7a → A7b → A8 → **CLOSE**
**Evidence:** [`lslam-quat-a1`](../evidence/lslam-quat-a1/REPORT.md) … [`lslam-quat-a8`](../evidence/lslam-quat-a8/REPORT.md), [`lslam-quat-close`](../evidence/lslam-quat-close/REPORT.md)
**Prior Euler Jacobian baseline (history):** `31b3721`

Promotion of quaternion to default is motivated by its mathematical properties (global attitude, no Euler singularities in the internal state) and **comparable** demonstrated operational performance on multirotor and fixed-wing Earth oval flights (A8). It is **not** a claim of statistically superior estimation accuracy.

## Supported representations

| `Attitude_representation` | Role |
|---------------------------|------|
| `quaternion` | **Default** production UAV path |
| `euler` | Supported alternative (explicit selection) |

Unknown values are rejected. There is **no** silent fallback between representations.

### State layout (both: robot size 13; landmarks from index 13)

| | Indices 0–3 | 4–6 | 7–9 | 10–12 |
|--|-------------|-----|-----|-------|
| Euler | unused, φ, θ, ψ | ω_b | p_n | v_b |
| Quaternion | qw, qx, qy, qz (WXYZ) | ω_b | p_n | v_b |

## Internal quaternion convention

Following A2/A3 review, LocalSLAM **retains** navigation-to-robot rotation:

| Symbol | Meaning |
|--------|---------|
| \(R(q)\) | `common::rotation_matrix_body_to_nav(q)` (frame-agnostic util) |
| Physical role | \(R(q) =\) `Euler_to_Ra2b(e)` \(= R_{n2r}\) (navigation → body) |
| \(R_{r2n}\) | \(R(q)^\top\) |
| Storage | Scalar-first WXYZ, Hamilton algebra |
| \(\omega, v\) | Body frame |
| \(p\) | Navigation frame |

**Do not** change Euler conventions to match NAM. Generic `common::quaternion_math` stays frame-agnostic.

### Prediction (noise_driven)

\[
\begin{aligned}
\delta q &= \mathrm{Exp}(-\omega_b\,\Delta t) \\
q^+ &= \mathrm{normalize}(\delta q \otimes q) \\
\omega^+ &= (1-\Delta t/\tau_r)\,\omega \\
p^+ &= p + R(q)^\top v_b\,\Delta t \\
v^+ &= (1-\Delta t/\tau_p)\,v
\end{aligned}
\]

Process noise unchanged: \(U=\mathrm{blkdiag}((\sigma_w\Delta t)^2 I,(\sigma_a\Delta t)^2 I)\), \(Q=J_{fu}UJ_{fu}^\top\) into \(\omega,v\). \(J_n\) folded into \(F\) — no second cov-normalize after predict.

**NAM adaptation note:** NAM uses body→world \(q\) with right \(q\otimes\mathrm{Exp}(+\omega\Delta t)\). LocalSLAM uses nav→body with left \(\mathrm{Exp}(-\omega\Delta t)\otimes q\).

## Supported prediction configurations

| Attitude | Allowed `Prediction_model` |
|----------|----------------------------|
| quaternion | **`noise_driven` only** (timestamp-driven UAV path) |
| euler | `noise_driven`, and legacy `differential_robot` / `odometry_vw_robot` |

Quaternion + legacy odometry / incompatible timing is **rejected** at `validate_prediction_configuration` (no entry into Euler-only predictors).

Legacy dataset configs (`mobile_params.yaml`, `omni_params.yaml`) set `Attitude_representation: euler` explicitly.

## Initialization Modes 0 / 1 / 2

| Mode | Euler | Quaternion |
|------|-------|------------|
| 0 | `init_euler_system_statet` | `system_init_quat_mode0` |
| 1 / 2 hist | Euler regression → C1 | `estimate_historical_attitude_quat` → `system_init_quat_c1` |

Session representation is locked for the estimation lifetime. Initial \(P_{qq}\) uses local rotational \(R_\theta\) mapped through left perturbation (rank ≤ 3, \(P_{qq}q\approx 0\)).

## Attitude / aux / visual updates

Quaternion attitude uses relative 3-observation form (A4) with existing \(\sigma_{\mathrm{att}}\) parameterization via `euler_attitude_R_variances`. Successful quat-session corrections apply `apply_post_correction_quaternion_normalization` (unit quat + radial-null on \(P_{qq}\) and q–cross blocks). Rejected measurements leave state unchanged.

Visual / feature / mapping models are representation-dispatched; gating and landmark policies are unchanged.

## Normalization and covariance

- Post-correction normalize on successful attitude / altitude / XY / speed / range / visual paths in quaternion session.
- Public angular covariance: transform via \(J_{\theta q}\) and congruent \(D\)-maps — do **not** copy quaternion component variances into 3-D angular fields.
- Joseph form is **not** used.

## Backward-compatible external interfaces

Internal quaternion state remains nav→body WXYZ. At publication:

- `robot_state[1:3]` = Euler RPY (never raw quaternion components).
- Public odometry orientation / twist / \(P_\theta\) via `convert_quat_state_to_public_odometry`.
- `dynamic_diag` emits physical Euler \((\phi,\theta,\psi)\) and physical attitude marginals at the CSV boundary.

Plot2 and legacy consumers that read RPY indices remain valid without consumer changes.

## Configuration and activation

**Default (omit or explicit):**

```yaml
/lslam:
  ros__parameters:
    Attitude_representation: "quaternion"   # also the declare_parameter default
    Prediction_model: "noise_driven"
```

**Select Euler:**

```yaml
Attitude_representation: "euler"
```

Optional merge overlay (forces Euler): [`config/lslam_quat_a7b_overlay.yaml`](../../config/lslam_quat_a7b_overlay.yaml).

## Preserved modeling assumptions

- Existing motion, measurement, and process-noise formulations.
- Existing estimator noise / init parameters (no retune in QUAT series).
- Feature matching, gating, landmark management policies.
- NAM, VMT, and GlobalSLAM production implementations untouched by this series.

## Operational validation (A8)

Matched live Earth aerial continuous oval (`earth_aerial.wbt`, `earth-rectangle`), rigid payload, LocalSLAM+Plot2, GlobalSLAM off:

| Run | XY RMSE | 3D RMSE | Att RMSE | Vis med ms |
|-----|--------:|--------:|---------:|-----------:|
| QUAD-E | 2.76 m | 3.64 m | 0.049° | 22.5 |
| QUAD-Q | 3.02 m | 3.68 m | 0.047° | 22.7 |
| FW-E | 10.04 m | 10.11 m | 0.146° | 24.3 |
| FW-Q | 9.90 m | 10.00 m | 0.143° | 24.5 |

Full report: [`lslam-quat-a8/REPORT.md`](../evidence/lslam-quat-a8/REPORT.md).

### Retained experimental limitations

- Matched live simulations rather than identical sensor replay.
- Historical fixed-wing horizontal RMSE ≈ 10 m in **both** representations.
- Comparable visual processing latency (~0.2 ms additional median in quaternion mode).
- Incomplete estimator-wide stage timing instrumentation (`comp_ms` / `pred_dt` not populated in those CSVs).
- Quaternion radial-null and full covariance verification primarily supported by regression tests.
- **No** demonstrated statistical superiority of either representation.

## Implementation map

| Item | Location |
|------|----------|
| Config + readiness gate | `attitude_representation.hpp` |
| Common quat math | `src/common/Transforms/quaternion_math.*` |
| Predict / attitude / visual / init | `ekf_quat_*.{hpp,cpp}` |
| Ingress + Euler-from-quat | `ekf_quat_ingress.*` |
| System init Modes 0/1/2 | `ekf_quat_system_init.*` |
| Public odometry | `odometry_conversions_quat.cpp` |
| Robotstate Euler pub | `localslam_component` / `get_lslam_data` |
| Config guard | `meas_time_config.hpp` |
| Diag physical Euler | `dynamic_diag.hpp` |
| Euler overlay | `config/lslam_quat_a7b_overlay.yaml` |
| Tests | `test_quat_*.cpp`, `test_attitude_representation_a2.cpp`, `test_quat_integration_a8.cpp` |
| A8 harness | `docs/evidence/lslam-quat-a8/` |

## Historical note (A1/A2)

A1 recommended body→nav / right \(\otimes\mathrm{Exp}(+\omega\Delta t)\). **A3 supersedes** that estimator proposal: internal \(q\) is nav→body. A2 evidence remains valid for util ↔ `Euler_to_Ra2b` equality.
