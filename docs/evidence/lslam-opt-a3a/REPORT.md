# LSLAM-OPT-A3a — Process-noise model and discretization audit

**Slice:** LSLAM-OPT-A3a  
**Module:** LocalSLAM (`noise_driven` UAV prediction only)  
**Predecessors:** LSLAM-OPT-A1 (PASS), LSLAM-OPT-A2 (PASS / B slightly worse ATE)  
**Date:** 2026-12-24  
**Production estimator changes:** **none** (investigation only)

| Gate | Result |
|------|--------|
| **Experimental / audit PASS** | **PASS** |
| **Recommended model for A3b** | **Candidate B** (continuous white angular/linear acceleration) with **Candidate C′** structured discrete approximation as the surgical production path |
| **A3b recommendation** | **GO** (implementation + regression; **no** parameter retuning in A3b unless approved) |

Retain the A1 discrete transition Jacobian. Do **not** restore the pre-A1 Jacobian.

---

## 1. Executive summary

The active UAV predictor injects process noise as

\[
U=\mathrm{blkdiag}\bigl((\sigma_w\Delta t)^2 I_3,\,(\sigma_a\Delta t)^2 I_3\bigr),\quad
Q_d=J_{fu} U J_{fu}^\top
\]

with \(J_{fu}\) selecting body-rate and body-velocity slots only. With the A1-corrected discrete \(F\), this is a **well-defined discrete map**, but it is **not** a continuous-time white-noise (or NAM-style piecewise-constant acceleration) model that is invariant under prediction partitioning.

**Primary mathematical findings**

1. **Units / semantics:** Implemented \(\sigma_w,\sigma_a\) behave as **per-step discrete intensities** with \(\mathrm{Var}(\Delta\omega)=(\sigma_w\Delta t)^2\) and \(\mathrm{Var}(\Delta v)=(\sigma_a\Delta t)^2\). They are **not** continuous spectral densities, and documentation does not establish a physical unit contract.
2. **Substep dependence:** For fixed physical interval \(T\) and undamped velocity, production accumulation scales as \(\sigma_a^2 T^2/N\). Refining substeps **reduces** injected process noise (→ 0 as \(N\to\infty\)).
3. **Same-step position hole:** Because \(Q_d\) has support only on \(\omega,v\), a **single** prediction over \(T\) adds **zero** position process-noise variance in that step; position process uncertainty appears only on later steps via \(F P F^\top\).
4. **Candidate B** (continuous white linear/angular acceleration + damping), discretized by Van Loan / exact OU, is partition-invariant under frozen linearization and matches analytic \(q_c T^3/3\) position growth.
5. **Candidate C** (\(\mathrm{Var}= \sigma^2\Delta t\) on the same slots) restores partition invariance for velocity/rate marginals but still lacks same-step \(P_{pp}/P_{pv}\) blocks unless extended to a structured series (**C′**).

A2’s tighter post-A1 covariances and mild ATE regression are **consistent** with fixing \(F\) while retaining a process-noise model that under-states uncertainty under fine substepping / measurement-time schedules — but A3a does **not** retune parameters or claim that fixing \(Q\) alone restores B1 RMSE.

---

## 2. Current production process-noise model

### 2.1 Nominal motion (unchanged; A1 Jacobian retained)

State (robot): unused\(x_0\); Euler \(e=(\phi,\theta,\psi)\); body rates \(\omega\); nav position \(p\); body velocity \(v\).

\[
\begin{aligned}
e^+ &= e + R_{b2e}(e)\,\omega\,\Delta t, &
\omega^+ &= (1-\Delta t/\mathrm{Tau}_r)\,\omega,\\
p^+ &= p + R_{r2n}(e)\,v\,\Delta t, &
v^+ &= (1-\Delta t/\mathrm{Tau}_p)\,v.
\end{aligned}
\]

Discrete \(F=\partial f_d/\partial x_{\mathrm{prior}}\) (A1). Call site: `prediction_euler_noise_driven` → `propagate_physical_interval` substeps \(\le\) `Pred_dt_max`.

### 2.2 Noise injection

```text
U = blkdiag( (Sigma_w * dt)^2 I_3, (Sigma_a * dt)^2 I_3 )
Jfu[:,0:3] → ω slots; Jfu[:,3:6] → v slots
Q_rr = Jfu U Jfu^T
P_rr ← F P_rr F^T + Q_rr;  P_rm ← F P_rm;  P_mm unchanged
```

Sources: `ekf_prediction.cpp` (U assembly), `ekf_Jacobians.cpp` (`Jfu`).

### 2.3 Effective parameters (representative UAV)

| Parameter | `quad_params_no_velocity_tfa300l.yaml` | A2 B1 effective YAML | Overlay example (`uav_accelerator_localslam.yaml`) |
|-----------|----------------------------------------:|---------------------:|---------------------------------------------------:|
| `Sigma_w` | 0.1 | 0.1 | 1.0 |
| `Sigma_a` | 3.0 | 3.0 | 5.5 |
| `Tau_r` | 1.0 | 1.0 | (base) |
| `Tau_p` | \(\sim 10^{17}\) (≈ 0 damp) | \(10^{17}\) | (base) |
| `Pred_dt_max` | 0.05 | 0.05 | (base) |

A3a numerical campaign uses the **A2 effective** tuple \((\sigma_w,\sigma_a,\tau_r,\tau_p)=(0.1,3.0,1.0,10^{17})\).

---

## 3. Noise parameter semantics and units

| Name | Documented intent | Inferred from implementation | Continuous vs discrete | Frequency dependence |
|------|-------------------|------------------------------|------------------------|----------------------|
| `Sigma_w` | “Prediction parameter”; no unit doc in YAML | Std of a **rate increment** \(\Delta\omega\) with \(\mathrm{sd}=\sigma_w\Delta t\) → suggests “accel-like” intensity with \(\Delta\omega\approx\sigma_w\Delta t\) at unit “σ” | **Discrete per substep** | **Yes** — refining \(\Delta t\) changes total \(\sum(\sigma_w\Delta t)^2\) |
| `Sigma_a` | Same | Std of \(\Delta v\) with \(\mathrm{sd}=\sigma_a\Delta t\) | Discrete per substep | **Yes** (same) |
| `Tau_r` | Rate damping time constant [s] | \(k_r=1/\tau_r\) in Euler/Jac | Deterministic | Mild via \((1-k_r\Delta t)\) |
| `Tau_p` | Velocity damping time constant [s] | Often \(\gg 1\) ⇒ near integrator | Deterministic | Mild |

**Not established:** spectral density \([\mathrm{rad}/s^2/\sqrt{\mathrm{Hz}}]\) or \([m/s^2/\sqrt{\mathrm{Hz}}]\); variance; NAM’s piecewise-constant accel σ over an interval.

Git/YAML history shows numerical retunes (`Sigma_a` 6→4→3 across configs) without a written stochastic contract. NAM (reference only) uses explicit \(\sigma_\alpha,\sigma_a\) as **interval piecewise-constant acceleration stddevs** with \(Q_n=\mathrm{diag}(\sigma^2)\) and analytical \(G(dt)\) — a **different** model.

---

## 4. Stochastic interpretation of the current implementation

### Candidate A (production)

**Implied model (honest reading):**

- Independent driving increments on \(\omega\) and \(v\) each substep.
- \(\Delta\omega\sim\mathcal N(0,(\sigma_w\Delta t)^2 I)\), \(\Delta v\sim\mathcal N(0,(\sigma_a\Delta t)^2 I)\), added **after** the nominal Euler map via \(Q_d\) (not through an acceleration-integrated \(G\)).
- Equivalent story: “constant angular/linear acceleration of magnitude \(\sigma\) over the substep, with unitless unit variance,” but **subdividing the same physical interval changes the story**.

**Validity assumptions**

- Prediction intervals are **comparable** to the interval at which \(\sigma\) was tuned.
- Substep count is approximately fixed (e.g. always \(\approx T/\mathrm{Pred\_dt\_max}\)).
- Same-step coupling of accel noise into \(p,e\) is neglected (or absorbed into empirical \(\sigma\)).

These assumptions conflict with **measurement-time propagation** and **variable gaps** (TIME-B2), where \(\Delta t\) and \(N\) vary.

**Deterministic damping** is separate: Euler \((1-k\Delta t)\) multiplies prior \(P\) through \(F\); it does not define \(Q_d\).

---

## 5. Analytical derivations

### 5.1 Scalar undamped (\(k=0\))

Production over \(N\) equal steps, \(dt=T/N\), \(P_0=0\):

\[
\mathrm{Var}(v)=\sum_{i=1}^{N}(\sigma\,dt)^2 = \sigma^2 T^2/N.
\]

Continuous white acceleration / Candidate C with \(q_c=\sigma^2\):

\[
\mathrm{Var}(v)=q_c T=\sigma^2 T \quad\text{(invariant in \(N\))}.
\]

### 5.2 Scalar OU \(dv=- \lambda v\,dt + \sqrt{q_c}\,dW\)

\[
\Phi=e^{-\lambda dt},\quad
Q=\frac{q_c}{2\lambda}(1-e^{-2\lambda dt})\ \ (\lambda>0),\quad
Q=q_c dt\ (\lambda=0).
\]

Euler nominal \(\Phi_E=1-\lambda dt\) with exact \(Q\) is a hybrid; stationary variance \(q_c/(2\lambda)\).

### 5.3 Continuous vehicle (Candidate B, level flight freeze)

\[
\dot e=\omega,\ \dot\omega=-k_r\omega+w_\alpha,\quad
\dot p=R(\psi)v,\ \dot v=-k_p v+w_a,
\]

with spectral densities \(q_{c,w},q_{c,a}\). Van Loan / block OU give \(Q_d\) including \(P_{pp},P_{pv},P_{ee},P_{e\omega}\).

Undamped white accel analytic: \(\mathrm{tr}(P_{pp})=q_{c,a} T^3\), \(\mathrm{tr}(P_{vv})=3 q_{c,a} T\) (three axes). For \(q_{c,a}=\sigma_a^2=9\), \(T=0.2\): \(\mathrm{tr}(P_{pp})=0.072\) — matched by the numerical Van Loan campaign.

---

## 6. Substep sensitivity experiments

Script: `scripts/process_noise_audit.py`  
Tables: `tables/summary.json`, `small_dt_limit.json`, `vehicle_substeps.json`, `monte_carlo_scalar.json`  
Plots: `plots/substep_sensitivity_blocks.png`, `cov_vs_time_substeps.png`, `scalar_undamped_substeps.png`, `schedule_trPpp.png`

### 6.1 Scalar undamped (\(\sigma=0.1\), \(T=1\))

| \(N\) | A \((\sigma dt)^2\) | C \(\sigma^2 dt\) | B \(q_c T\) |
|------:|--------------------:|------------------:|------------:|
| 1 | 0.0100 | 0.0100 | 0.0100 |
| 50 | **0.0002** | 0.0100 | 0.0100 |

Production variance collapses under refinement.

### 6.2 MC confirmation (\(\sigma_a=3\), \(T=0.2\))

Empirical vars match \(\sigma^2 T^2/N\) (A) and \(\sigma^2 T\) (C/B) within sampling error (`tables/monte_carlo_scalar.json`).

### 6.3 Vehicle model (A1 \(F\), \(T=0.2\), \(\psi=0.4\), noise-only \(\mathrm{tr}(P_{pp})\))

| Schedule | A | C | B (Van Loan) |
|----------|--:|--:|-------------:|
| single | **0** | **0** | **0.072** |
| equal \(N=2\) | 0.0027 | 0.027 | 0.072 |
| equal \(N=4\) (`Pred_dt_max`) | 0.0024 | 0.047 | 0.072 |
| equal \(N=10\) | 0.0012 | 0.062 | 0.072 |
| irregular | 0.0019 | 0.052 | 0.072 |

**Isolation:** \(P_0=0\) ⇒ pure process noise; separate runs with \(\sigma=0\) isolate deterministic \(F\) propagation of initial \(P\). Symmetry/PSD held in all reported cases.

**Deterministic vs noise:** Euler \(F\) composition vs exact \(\Phi\) differs at \(O(dt^2)\) per step; the **dominant** \(N\)-dependence of A is the \((\sigma dt)^2\) law, not Euler truncation (C and B stay flat for \(P_{vv}\) while A falls).

---

## 7. Candidate stochastic models

### Candidate A — Existing discrete model

- **Pros:** Matches current code; cheap; A1 \(F\) already verified.
- **Cons:** Partition-dependent; same-step \(P_{pp}=0\); parameters lack continuous units; incompatible in spirit with variable \(\Delta t\) measurement-time prediction.
- **Role:** Documented baseline; **not** recommended as the long-term stochastic law.

### Candidate B — Continuous-time white-noise-driven model

- Drive \(\dot\omega\) and \(\dot v\) with white noise (angular/linear acceleration); keep deterministic damping.
- Discretize with Van Loan (frozen \(A(x^-)\)) or exact OU blocks at level attitude.
- **Pros:** Standard stochastic interpretation; partition-invariant under freeze; correct \(P_{pp}/P_{pv}\) structure; aligns with continuous-time Kalman practice.
- **Cons:** State-dependent \(R_{b2e},R_{r2n}\) require freeze or re-linearization policy; slightly more compute; **parameter meaning changes** (need \(q_c\) or \(\sigma\) as spectral density).
- **Frozen-linearization assumption:** \(A\) held at prior Euler/heading for each substep (same spirit as EKF \(F(x^-)\)).

### Candidate C — Practical discrete approximation

- Minimal change: keep \(J_{fu}\) slots but set \(U=\mathrm{blkdiag}(\sigma_w^2\Delta t\,I,\sigma_a^2\Delta t\,I)\) treating \(\sigma^2\) as spectral density.
- Restores \(P_{vv}/P_{\omega\omega}\) partition invariance; **still** same-step \(P_{pp}=0\).
- **Candidate C′ (recommended implementable form):** structured first-order / Van Loan series under Euler \(F\):

\[
Q_{vv}=q_a\Delta t,\quad
Q_{pv}=R_{r2n}\tfrac{q_a\Delta t^2}{2},\quad
Q_{pp}=R_{r2n}\tfrac{q_a\Delta t^3}{3}R_{r2n}^\top
\]

(and analogously for \((e,\omega)\) with \(R_{b2e}\)), optionally with OU closed forms when \(k\neq 0\).

NAM’s \(G Q_n G^\top\) (piecewise-constant accel per interval) is a sibling discrete model; **not** transplanted here (different state/attitude representation). Useful as a design check only.

---

## 8. Damping interaction

| Construction | Transition | Noise |
|--------------|------------|-------|
| Exact OU | \(e^{-\lambda dt}\) | \(\frac{q_c}{2\lambda}(1-e^{-2\lambda dt})\) |
| Production | Euler \(1-\lambda dt\) | \((\sigma\Delta t)^2\) (A) |
| Hybrid | Euler \(F\) | exact OU / Van Loan \(Q\) |

With \(\mathrm{Tau}_p\to\infty\), linear channel is undamped (A2 config). Rate channel uses \(\mathrm{Tau}_r=1\): exact stationary \(\mathrm{Var}(\omega)=q_{c,w}/(2k_r)\). Production A does **not** converge to that stationary law under refinement.

**Do not** silently replace Euler damping in A3b; keep nominal \(f_d\), change \(Q_d\) only (unless a later approved slice redesigns damping).

---

## 9. Numerical reference comparisons

| Check | Result |
|-------|--------|
| Scalar A vs \(T^2/N\) | Match (analytic + MC) |
| Scalar C/B vs \(q_c T\) | Match |
| Vehicle B \(\mathrm{tr}(P_{pp})\) vs \(q_a T^3\) | 0.072 = 0.072 |
| PSD / symmetry | PASS for A/B/C in campaign |
| Small-\(dt\) limit | A→0; C→ plateau; B constant |
| Euler-\(F\) + Van Loan \(Q\) (`B_eulerF`) | Intermediate; documents hybrid (tables in `vehicle_substeps.json`) |

Complexity: A/C = \(O(1)\) diag fills; C′ / B block = small dense 6×6 Van Loan or closed-form series — negligible vs visual update.

---

## 10. Parameter compatibility and migration

| Question | Answer |
|----------|--------|
| Keep numeric `Sigma_*` with same meaning? | **No** — meaning changes if switching A→B/C. |
| Dimensional conversion? | For a **reference** interval \(dt_\star\) (e.g. 0.05 s): \(\sigma^{\mathrm{(A)}} dt_\star \approx \sqrt{q_c\, dt_\star}\) ⇒ \(q_c \approx (\sigma^{\mathrm{(A)}})^2 dt_\star\). This matches **one** step length only — **not** all schedules. |
| Preserve behavior across arbitrary \(\Delta t\)? | **Cannot** without changing the model; conversion is approximate compatibility at \(dt_\star\). |
| New names/units? | Prefer `Sigma_alpha_psd` / `Sigma_accel_psd` (or `Qc_w`, `Qc_a`) with documented \([(\mathrm{rad}/s^2)^2/\mathrm{Hz}]\), \([(m/s^2)^2/\mathrm{Hz}]\). |
| Empirical calibration after A3b? | **Yes** — expected as A3c (or approved A3b follow-on); A2 already shows historical σ were entangled with broken \(F\) + model A. |

---

## 11. Computational considerations

- Production path already forms dense \(13\times13\) \(F P F^\top\); adding structured \(Q_{pp}/Q_{pv}\) is cheap.
- Full Van Loan on 12-D each substep is unnecessary if C′ closed forms are used.
- No embedded concern identified for C′/B-blocks at `Pred_dt_max=0.05`.

---

## 12. Recommended production formulation

**Prefer Candidate B as the stochastic law; implement Candidate C′ (structured discrete \(Q_d\) consistent with Euler \(f_d\) and continuous white accel/α) as the surgical A3b change.**

Rationale:

1. Mathematical correctness under variable \(\Delta t\) / substepping (measurement-time architecture).
2. Physical interpretability (accel / angular-accel excitation).
3. Compatibility with existing nominal Euler model (keep \(f_d\), A1 \(F\); replace \(U\)/\(Q_d\) assembly).
4. Numerical stability (PSD by construction if series/Van Loan used carefully).
5. Low compute.
6. Clear migration story (new units + later calibration).

**Explicitly not recommended:** keeping A as the intended continuous-time model; “fixing” A2 RMSE by reverting A1.

---

## 13. Proposed LSLAM-OPT-A3b scope

**In scope (surgical)**

1. Replace process-noise assembly in `prediction_euler_noise_driven` / Jac noise path with C′ (or thin Van Loan helper) evaluated at the **prior** state.
2. Document parameter units; optionally introduce new ROS params with aliases.
3. Gtests: partition invariance (fixed \(T\), vary \(N\)); small-\(dt\) limits; PSD; comparison to analytic scalar/vehicle references; A1 FD Jac regressions still green.
4. Evidence replay optional smoke (not full tuning).

**Out of scope / needs approval**

- Changing `Sigma_w` / `Sigma_a` numeric defaults.
- Full B1/rect75 calibration campaign (A3c).
- Replacing Euler damping with exact OU mean.
- Transplanting NAM \(G\)/quaternion noise.

**User approval required before A3b ships defaults that alter flight behavior** even if math is corrected with a \(dt_\star\) conversion.

---

## 14. Limitations and unresolved decisions

1. Frozen linearization vs nonlinear re-linearization error not fully bounded in maneuvering attitude (campaign used level-flight freeze + production \(F\) at \(\phi=\theta=0\)).
2. Which \(q_c\) initialization (`dt_\star` conversion vs leave σ unchanged with new meaning) is a **product decision**.
3. Overlay configs with different `Sigma_*` need a migration note.
4. Formal NIS/NEES after Q change deferred to post-A3b calibration.
5. A2 nondeterminism / single-bag limits still apply to any later accuracy claims.

---

## Files created (this slice)

- `docs/evidence/lslam-opt-a3a/REPORT.md` (this file)
- `docs/evidence/lslam-opt-a3a/scripts/process_noise_audit.py`
- `docs/evidence/lslam-opt-a3a/tables/*`, `plots/*`
- `docs/evidence/lslam-opt-a3a/initial_status.txt`

**Production estimator:** unchanged in A3a (A1 working-tree corrections preserved, not extended).

---

## Concise technical summary

- Production \(Q_d=J_{fu}\mathrm{diag}((\sigma\Delta t)^2)J_{fu}^\top\) is a **partition-dependent discrete** model; undamped \(\mathrm{Var}(v)\propto T^2/N\); single-step position process noise is **zero**.
- Continuous white-accel (**B**) / spectral \(\sigma^2\Delta t\) (**C**) are partition-robust; B also supplies \(P_{pp}/P_{pv}\).
- **Recommend B law + C′ structured \(Q_d\) for A3b**; keep A1 \(F\); **do not** tune σ in A3a/A3b without approval.
- **GO for LSLAM-OPT-A3b.** No commit/push.
