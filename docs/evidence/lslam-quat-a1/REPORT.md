# LSLAM-QUAT-A1 — Comparative LocalSLAM / NAM quaternion audit and design

**Slice:** LSLAM-QUAT-A1  
**Mode:** Source audit + technical design (no production implementation)  
**Date:** 2026-12-24  
**Verdict:** **PASS** (design complete; implementation not started)  
**Recommendation:** **GO** for incremental quaternion-mode implementation under the constraints below

**Design draft:** [`docs/design/localslam-quaternion-attitude.md`](../../design/localslam-quaternion-attitude.md)  
**Reuse matrix:** [`tables/reuse_adaptation_matrix.csv`](tables/reuse_adaptation_matrix.csv)  
**Status snapshot:** [`initial_status.txt`](initial_status.txt)

Predecessors: LSLAM-OPT-A1 (discrete \(F\)), A3a (process noise audit), A4 (measurement/init Jacobians); manual quad/FW smoke (Mode 1).

---

## 1. Executive summary and verdict

Introducing an **optional direct-state quaternion attitude** into LocalSLAM is **feasible** without duplicating the full estimator, without an error-state formulation, and without a LocalSLAM→NAM dependency.

| Decision | Recommendation |
|----------|----------------|
| Default | Keep **Euler** production path unchanged |
| State size | Keep **13 + 3N**; put \(q\) in indices **0–3** (replace unused slot + Euler) |
| Motion | Keep **body velocity**, \(p^+=p+R(q)v_b\Delta t\), Tau damping, \((\sigma\Delta t)^2\) process noise |
| Timing | Keep measurement-time / substep prediction (A1) |
| Convention | **NAM** scalar-first Hamilton, body→nav, right \(\otimes\mathrm{Exp}\) |
| Legacy LS quat code | **Do not revive** as-is (wrong \(v\) frame, Jac-after-propagate, weak attitude update) |
| NAM | **Reuse** pure math (`quaternion_math`, cov-normalize pattern, relative attitude obs, \(\partial R/\partial q\)); **do not** transplant \(v_W\) / \(G Q_n G^T\) / full filter |
| Integration | Representation-dependent helpers inside existing EKF; shared landmark/timing/linear \(H\) |

**GO** for implementation slices starting with configuration + shared utilities (no live quaternion estimation until prediction + attitude + visual/init are complete).

---

## 2. Initial repository status

| Item | Value |
|------|-------|
| HEAD | `af48a7a101348ecacf892056319d1040fd1884b8` |
| Branch | `main...origin/main` |
| Pre-existing WT | LSLAM-OPT A1/A4 LocalSLAM + `vision.cpp` + A1/A4 tests (uncommitted) |
| This slice | Documentation / evidence only — **no production code edits** |

See `initial_status.txt`.

---

## 3. Current LocalSLAM architecture and state layout

### 3.1 Production Euler layout (confirmed)

Authoritative comments and code in `ekf_prediction.cpp` / A1 report:

| Index | Symbol | Meaning |
|------:|--------|---------|
| 0 | — | Unused compatibility slot (`x(0)=0` at Euler init) |
| 1–3 | \(e\) | Euler \(\phi,\theta,\psi\) [rad], nav←body via `Euler_to_Ra2b_colum_major` |
| 4–6 | \(\omega_b\) | Body angular rate |
| 7–9 | \(p_n\) | Position (internal nav) |
| 10–12 | \(v_b\) | **Body** linear velocity |
| 13+ | \(m_i\) | Static XYZ landmarks (3 each); first landmark at 13 when robot block is full |

`PAR.Robot_state_size` default **13**. Augmentation: `feat.idx_i_state = old_x_size`.

### 3.2 Production prediction (post–A1)

- Path: `propagate_physical_interval` → `prediction_euler_noise_driven` only for UAV timestamp cycle.
- \(f_d\): \(e^+=e+R_{b2e}\omega\Delta t\), \(\omega^+=(1-\Delta t/\tau_r)\omega\), \(p^+=p+R_{r2n}v\Delta t\), \(v^+=(1-\Delta t/\tau_p)v\).
- \(F=\partial f_d/\partial x_{\mathrm{prior}}\) via `Jac_euler_noise_driven_model` (A1).
- \(U=\mathrm{blkdiag}((\sigma_w\Delta t)^2I,(\sigma_a\Delta t)^2I)\); \(Q=J_{fu}UJ_{fu}^T\) (A3a semantics retained).

### 3.3 Layout compatibility for quaternion

**Same 13-D robot block is safe** if:

- Attitude occupies **0–3** as unit quaternion.
- Indices **4–12** and landmark indexing stay identical.
- All Euler-hardcoded sites (predict Jac, attitude \(H\), visual/init \(\partial/\partial e\), odometry conversion, diagnostics) gain representation branches or helpers.

**Hidden assumptions to clear:**

- Index 0 treated as “null” / zero variance in Euler init (`p_ini(0)`).
- `FEAT::duv_dx` is \(2\times13\) with attitude in columns 1–3.
- `convert_euler_state_to_public_odometry` reads \(x[1{:}3]\).
- Visual init comments require Euler in state (`ekf_visual_init_feats.cpp`).
- Dynamic diag snapshots Euler from 1–3.

None of these block a dual-representation design; all are **call-site** work.

---

## 4. Legacy LocalSLAM quaternion inventory

| ID | Location | Role | Status | Reuse |
|----|----------|------|--------|-------|
| Q1 | `prediction_quat_noise_driven` | \(q^+=\mathrm{norm}(M q)\); \(p^+=p+v\Delta t\) | Inactive | **Retire** — nav-style \(v\), not body \(R(q)v\) |
| Q2 | `Jac_quat_noise_driven_model2` | Analytic \(F\) for Q1 | Inactive | **Retire / reference only** — Jac after propagate; comment index confusion |
| Q3 | `init_quat_system_state` | DCM→quat into 0–3 | Commented out | Replace with verified init |
| Q4 | `Attitude_quat_Update` | 4-vector \(z-h\), \(H=I_4\), sign hacks | Inactive | **Retire** — no hemisphere innovation; bad \(R\) |
| Q5 | `Speed_Update2` | Speed via `quat2R`; \(H_q\) mostly disabled | Inactive | Ignore |
| Q6–Q8 | `Ra2b_TO_Quat_a2b`, `quat2R_*`, `dcm_to_quat_wxyz` | DCM↔quat | Active for **I/O** | **Retain** for publish/legacy helpers |
| Q9 | `quaternion_usable` | IMU ingress check | Active | Retain |

**No** LocalSLAM unit tests cover Q1–Q5. Treat as obsolete architecture, not a drop-in quaternion mode.

---

## 5. NAM quaternion machinery inventory

Core (ROS-free `nam_core`):

| Capability | API (representative) | Verification |
|------------|----------------------|--------------|
| Hamilton ⊗, conjugate, normalize, Exp, Log, Jn, L/R_mult, \(R_{WB}\) | `quaternion_math.*` | `test_nam_quaternion_math` |
| Cov normalize prefix | `normalize_quaternion_state_covariance` | `test_nam_covariance_normalize` |
| Discrete \(F\) / \(G\) | `navigation_jacobians`, `navigation_process_noise` | FD suites |
| Attitude 3-obs | `navigation_measurements` | attitude update tests |
| \(\partial(R^\top d)/\partial q\) | `visual_jacobians` | `test_nam_visual_jacobians` |
| AHRS XYZW / RPY | `ahrs_compatibility` | ROS conversion tests |
| Init \(P_{qq}\) from \(R_\theta\) | `construct_initial_quaternion_covariance` | init tests |

**NAM vs LocalSLAM (do not conflate):**

| Topic | NAM | LocalSLAM (keep) |
|-------|-----|------------------|
| Velocity | \(v_W\) | \(v_b\) |
| \(p\) rate | \(\dot p=v_W\) | \(R(q)v_b\) |
| Damping | \(\mathrm{e}^{-\lambda\Delta t}\) integrals | \(1-\Delta t/\tau\) |
| Process noise | \(G Q_n G^\top\) | \(J_{fu}U J_{fu}^\top\), \(U=(\sigma\Delta t)^2\) |
| Attitude state | Always quat | Euler default |

---

## 6. Quaternion convention comparison

| Topic | Active Euler LS | Legacy LS quat | NAM | Recommendation |
|-------|-----------------|----------------|-----|----------------|
| Storage | N/A (Euler) | scalar-first in 0–3 | scalar-first WXYZ | **NAM** |
| Algebra | N/A | \(M(\omega\Delta t/2)\) left on \(q\) | Hamilton right \(\otimes\mathrm{Exp}\) | **NAM** |
| \(R\) meaning | \(R_{r2n}\): body→nav | Comments mixed (n2b / n2c / nav \(v\)) | \(R_{WB}\): body→world | **body→nav = \(R(q)\)** |
| \(\omega\) frame | body | body (code) / nav (some comments) | body | **body** |
| ROS | IMU→internal DCM/Euler (\(D\) map) | — | XYZW↔WXYZ, REP-145 | Keep LS sensor \(D\) at boundary; store **body→nav** \(q\) internally |
| Sign | Euler wraps | Ad-hoc component flips | `quat_align_sign` | **NAM** |

**Do not assume** `Ra2b_TO_Quat_a2b` output equals NAM \(q_{WB}\) without a DCM convention check (both are scalar-first; validate with shared DCM fixtures in A2).

---

## 7. Function-level reuse matrix

Machine-readable: `tables/reuse_adaptation_matrix.csv`.

Summary classes:

- **Retain LS (representation-independent):** timing, alt/XY/range/speed \(H\), landmark aug/delete, A3a \(U\), A1 prior-\(F\) discipline.
- **Reuse / adapt NAM math:** `quaternion_math`, cov-normalize, relative attitude obs, \(\partial R/\partial q\), AHRS convert patterns — via **common** or **LocalSLAM-owned copy**, not package link.
- **Adapt to LS motion:** discrete \(F\) with \(R(q)v_b\) and Tau damping (not NAM \(F\) wholesale).
- **Retire:** legacy LS quat predict / Jac / Attitude_quat / Speed_Update2 as production paths.

---

## 8. Proposed quaternion state layout

As in §3 table (quaternion mode). Feasibility: **yes**, with systematic call-site updates. Landmark start index **13** preserved.

---

## 9. Proposed prediction model and Jacobians

\[
q^+=\mathrm{normalize}(q\otimes\mathrm{Exp}(\omega_b\Delta t)),\quad
\omega^+=(1-\Delta t/\tau_r)\omega,\quad
p^+=p+R(q)v_b\Delta t,\quad
v^+=(1-\Delta t/\tau_p)v
\]

Discrete \(F\) at **prior** (A1):

| Block | Content |
|-------|---------|
| \(F_{qq}\) | \(J_n\,R_{\mathrm{mult}}(\delta q)\) (NAM pattern) |
| \(F_{q\omega}\) | chain \(J_n L(q) J_{\mathrm{Exp}}\) |
| \(F_{\omega\omega}\) | \((1-\Delta t/\tau_r)I\) |
| \(F_{pp}\) | \(I\) |
| \(F_{pq}\) | \(\partial(R(q)v)/\partial q\,\Delta t\) |
| \(F_{pv}\) | \(R(q)\,\Delta t\) |
| \(F_{vv}\) | \((1-\Delta t/\tau_p)I\) |
| \(J_{fu}\) | noise into \(\omega,v\) (same slots as Euler) |

Reuse NAM expressions for \(F_{qq}\), \(F_{q\omega}\), \(J_n\), Exp. Derive \(F_{pq}\) for **body** \(v\) (NAM’s \(F_{pq}=0\) because \(\dot p=v_W\)).

---

## 10. Normalization and augmented covariance

- **Predict:** fold \(J_n\) into \(F\); do **not** apply full cov-normalize again after predict (NAM A2a.4b).
- **After measurement/Joseph that can move \(q\):** `normalize_quaternion_state_covariance` on robot prefix + cross-blocks to landmarks:
  - \(P_{qq}'=J_n P_{qq} J_n^\top\)
  - \(P_{qr}'=J_n P_{qr}\), \(P_{rq}'=(P_{qr}')^\top\)
  - \(P_{rr}\) unchanged
- Expect **radial null** in \(P_{qq}\) (rank-deficient); LS already uses PSD-tolerant paths in places — do not add new “stabilization” unless a concrete failure appears.
- Prefer **block** ops over building a full \(N\times N\) \(J\).

---

## 11. Attitude measurement formulation

**Recommended:** NAM relative 3-vector observation

\[
z = 2E(q_{\mathrm{ref}}^\ast\otimes q_{\mathrm{meas}}),\quad
h = 2E(q_{\mathrm{ref}}^\ast\otimes q),\quad
H = \partial h/\partial x
\]

with local \(R_\theta\) (rad²), sign alignment to prediction, Joseph update, then cov-normalize.

**Uncertainty:** map existing Euler-axis `Sigma_att_update` / yaw sigma into \(R_\theta\) via documented right-perturbation construction (`construct_initial_quaternion_covariance` / `attitude_noise_transform` pattern). **No retuning** in early slices — document interpretation only.

**Reject** legacy 4×4 diagonal `Sigma_att_update` on quaternion components.

---

## 12. Remaining measurement adaptations

| Measurement | Nominal \(h\) | \(H\) attitude cols | Post-update normalize? |
|-------------|---------------|---------------------|------------------------|
| Altitude | \(z\) | none | if cross-cov moves \(q\): yes |
| External XY | \((x,y)\) | none | yes (same) |
| Speed | \(v_b\) | none | yes |
| Range-to-base | \(\sqrt{x^2+y^2}\) | none | yes |
| Attitude | see §11 | \(q\) block | yes |
| Visual | projection | \(\partial/\partial q\) | yes |

Representation-independent update skeleton stays shared.

---

## 13. Visual observation adaptations

Chain (A4): \(P_c=R_{n2c}(m-r)-\cdots\) → pinhole → Distort@**undistorted** → \(H\).

- Replace `Jac_euler_2_rotMat_*` with quaternion rotation derivatives (NAM `rotated_vector_quaternion_jacobian`).
- Keep A4 Distort evaluation point.
- Optional `Visual_update_attitude_update` gates attitude columns as today.
- **Do not** convert \(q\to e\) solely to reuse Euler visual Jac (singularities).

---

## 14. Feature initialization adaptations

- Undelayed range / horizontal-plane and delayed depth: same geometry; attitude derivatives become \(\partial R/\partial q\).
- Preserve A4 delayed **`by_P`** (not transpose) meaning for the \(R_{r2n}\) path.
- Augmentation Schur / `idx_i_state` shared.

---

## 15. Initialization and external interfaces

| Path | Quaternion mode |
|------|-----------------|
| Mode 0 legacy | Instant \(q\) from AHRS (via DCM or direct) |
| Mode 1/2 historical | Prefer Log_q WLS on attitude history (NAM); keep XY slope→**body** \(v\) via \(R(q)\) |
| Mode 2 aiding | Unchanged XY fusion after \(t_0\) |
| `~/odometry` | Publish \(q\) with existing public frame map; 3×3 angular cov from right-perturbation Jacobian |
| `Robotstate` | Prefer internal \(q\); Euler fields diagnostic-only if retained |
| Plot2 | Continues to consume odom/path/landmarks/GT — no contract break if odom stays valid |

---

## 16. Configuration mechanism

```yaml
Attitude_representation: "euler"   # or "quaternion"
```

- Default `euler`; existing YAML unmodified remains valid.
- Validate at parameter load; reject unknown strings.
- Fixed for session (set before first `system_init`).
- Gate: quaternion predict/update/visual/init must all be present before enabling in launch/smoke (compile-time or runtime “incomplete mode” refuse).

No conflict with `Prediction_model: noise_driven` (still required for UAV).

---

## 17. Minimal integration architecture

```
src/common/Transforms/   # optional: lifted quaternion_math + cov_normalize
src/localslam/src/
  attitude_representation.hpp   # enum + accessors (e / q views)
  ekf_prediction.cpp            # branch f_d / F
  ekf_Jacobians.cpp             # quat F blocks; visual/init ∂R/∂q
  ekf_attitude_update.cpp       # euler vs relative-quat update
  ekf_visual_*.cpp              # call quat Jac helpers
  odometry_conversions.cpp      # publish from e or q
  parameters.*                  # Attitude_representation
```

Avoid: second EKF class; LocalSLAM linking NAM; deep virtual hierarchy.

---

## 18. Expected files / functions to modify (implementation phase)

| Area | Likely touch points |
|------|---------------------|
| Config | `parameters.hpp/cpp`, `localslam_params.yaml` (document default only) |
| Predict | `prediction_euler_noise_driven` sibling; `Jac_*`; `propagate_physical_interval` dispatch |
| Attitude | `Attitude_euler_Update` sibling; disable `Attitude_quat_Update` |
| Visual/init | `Jac_e_uv_XYZ`, `Jac_e_init_*`, `ekf_visual_match_feats`, `ekf_visual_init_feats` |
| Init | `system_init`, `system_init_c1_orientation`, historical path |
| I/O | `odometry_conversions`, `get_lslam_data`, Robotstate fill |
| Tests | New quat FD suites; **keep** all Euler A1/A4 tests green |
| Legacy | Leave Q1–Q5 uncalled; mark deprecated in comments |

---

## 19. Mathematical verification strategy

| Component | Method |
|-----------|--------|
| \(f_d\), \(F\) | Central FD on ambient \(q\) with **same** normalize-in-\(f_d\) as analytic; prior evaluation |
| \(J_n\) | FD of \(q/\|q\|\) |
| Sign | \(q\) vs \(-q\) same \(R\); innovation after align |
| Near \(\omega=0\) | Exp series / \(F_{qq}\) projector |
| Euler singularities | Quat mode must remain well-conditioned where Euler \(R_{b2e}\) blows up |
| Augmented \(P\) | Dense \(F_{\mathrm{aug}}\) vs block update (A1 style) |
| Attitude \(H\), \(T R_\theta T^\top\) | FD + known-answer |
| Visual / init | FD; preserve A4 Distort and delayed `by_P` cases |
| Euler regression | Full LocalSLAM suite must PASS with default `euler` |

Perturbation convention: analytic and FD must both differentiate the **same** normalized (or pre-normalized) map — document per test.

---

## 20. Incremental implementation roadmap

| Slice | Objective | Depends | Acceptance |
|-------|-----------|---------|------------|
| **A2** | `Attitude_representation` + accessors + shared quat math (+ tests); quarantine legacy LS quat calls | A1 | Euler default unchanged; invalid config rejects; **no** live quat filter yet |
| **A3** | Quat \(f_d\) + \(F\) + \(U\) + aug \(P\) predict | A2 | FD PASS; A1 Euler path untouched |
| **A4** | Attitude (+ linear meas normalize policy) | A3 | Relative-obs update PASS; Mode 0/1 smoke |
| **A5** | Visual \(\partial R/\partial q\) | A3–A4 | FD; A4 Distort regression |
| **A6** | Feature init Jac + aug | A5 | FD; A4 delayed `by_P` preserved in Euler |
| **A7** | Init modes + odom/Robotstate + Plot2 smoke | A4–A6 | Contracts hold; Mode 1 XY-velocity init still works |
| **A8** | Euler regression + comparative MC/FW | A7 | Euler metrics unchanged; quat mode opt-in experiments |

Incomplete quaternion mode must **refuse enable** or refuse config until A3–A6 gates pass.

---

## 21. Risks, limitations, decisions needing approval

1. **Internal frame \(D\) vs NAM ENU/FLU** — approve boundary conversion tests before claiming bit-identical \(R(q)\).
2. **Lift NAM math to `common` vs copy into LocalSLAM** — packaging choice (prefer common for VMT/NAM/LS sharing long-term).
3. **Attitude noise:** document \(R_\theta\) mapping without changing numeric YAML — confirm acceptable.
4. **Do not** adopt NAM \(G Q_n G^T\) here (A3a policy).
5. **Visual attitude coupling** off by default in some profiles — quat mode must respect same flag.
6. Working-tree A1/A4 corrections must remain the Euler baseline during implementation.

---

## 22. GO / NO-GO

**GO** for implementation starting at **A2**, under:

- Direct-state only; Euler default; 13+3N layout; NAM convention; body \(v\); A1/A3a/A4 preserved; no LocalSLAM→NAM link; legacy LS quat retired from production use.

**NO-GO** items for this slice: production edits, commits, parameter tuning, error-state EKF, reviving untested legacy quat predict/update as-is.

---

## Concise technical summary

1. **Feasibility:** Feasible; **PASS / GO** for phased implementation.  
2. **State layout:** 0–3 \(q\) (WXYZ), 4–6 \(\omega_b\), 7–9 \(p\), 10–12 \(v_b\), 13+ landmarks.  
3. **Convention:** NAM scalar-first Hamilton, body→nav, right \(\otimes\mathrm{Exp}\).  
4. **Reusable LS quat:** DCM I/O helpers only; **not** legacy predict/update.  
5. **Reusable NAM:** `quaternion_math`, cov-normalize, relative attitude obs, \(\partial R/\partial q\), AHRS convert patterns (adapted / copied).  
6. **Missing:** LS-specific \(F_{pq}\) for body \(v\); wired predict/update/visual/init; config gate.  
7. **Attitude meas:** NAM-style 3-vector relative quat + \(R_\theta\) + sign align.  
8. **Architecture:** In-EKF representation helpers + shared common math; no second estimator.  
9. **Effort / risks:** Medium–large (visual/init Jacobians dominate); frame-boundary and incomplete-mode gating are main risks.  
10. **First slice:** A2 — config + utilities + quarantine (no live quat yet).  
11. **Approvals needed:** common vs copy; \(R_\theta\) mapping from existing sigmas; confirm body→nav \(q\) vs internal \(D\).  
12. **GO/NO-GO:** **GO** for A2+ under listed constraints; **no production changes in A1**.
