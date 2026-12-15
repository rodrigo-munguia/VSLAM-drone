# ADR — LocalSLAM three-mode initialization

**Status:** Proposed (A1b/A1c/A2/A2v/A3/A4, 2026-12-10) — Mode 2 lifecycle + handover **implemented**; A5 operational validation next  
**Scope:** LocalSLAM session initialization, temporary navigation aiding, handover  
**Project:** VSLAM-drone  
**Evidence:**  
- [`docs/evidence/vslam_ls_init_a1/REPORT.md`](../evidence/vslam_ls_init_a1/REPORT.md) (baseline investigation)  
- [`docs/evidence/vslam_ls_init_a1b/REPORT.md`](../evidence/vslam_ls_init_a1b/REPORT.md) (**authoritative** architecture / Mode 1–2 convention)  
- [`docs/evidence/vslam_ls_init_a1c/REPORT.md`](../evidence/vslam_ls_init_a1c/REPORT.md) (independent yaw measurement noise)  
- [`docs/evidence/vslam_ls_init_a2/REPORT.md`](../evidence/vslam_ls_init_a2/REPORT.md) (Mode 1 / C1 implementation)  
- [`docs/evidence/vslam_ls_init_a2v/REPORT.md`](../evidence/vslam_ls_init_a2v/REPORT.md) (Mode 1 Webots smoke)  
- [`docs/evidence/vslam_ls_init_a3/REPORT.md`](../evidence/vslam_ls_init_a3/REPORT.md) (external XY history / EKF update)  
- [`docs/evidence/vslam_ls_init_a4/REPORT.md`](../evidence/vslam_ls_init_a4/REPORT.md) (Mode 2 lifecycle / handover)  
**Base revision:** `c6bd7a3` (`main`) + A1c–A4 LocalSLAM (+ webotbridge provider) changes

## Context

LocalSLAM’s primary product goal is **reliable translational (XY) navigation** in GPS-denied flight. Onboard AHRS remains authoritative for flight control; LocalSLAM attitude exists to support position estimation, visual geometry, and propagation — not as a stand-alone absolute-attitude product.

Operators need:

1. Unchanged legacy initialization (default).  
2. Better initialization under motion using short **complete** attitude history (roll, pitch, yaw into EKF states).  
3. Temporary external horizontal position aiding before GPS-denied operation, **without** resetting or transforming the estimator at handover.

The estimator core must remain independent of PX4 / UAV Accelerator / Webots-specific APIs.

## Decision

### Two initialization conventions, three modes, one EKF

| Mode | Id (config) | Init / frame | XY aiding |
|------|-------------|--------------|-----------|
| **0** | `legacy_instant` | Current instant init; init-relative yaw via `yaw_at_home`; \(x(3)\approx\mathrm{Robot\_init\_yaw}\) (typically 0) | None |
| **1** | `historical_attitude` | Historical \((\hat\phi,\hat\theta,\hat\psi)(t_0)\) written to EKF Euler states; **C1** nav frame (horizontal axes independent of body heading at \(t_0\)); \(x,y=0\) | None |
| **2** | `navigation_aided` | **Same** initial state and C1 convention as Mode 1 | Temporary external XY into the live EKF during preparation; permanent cutoff at handover |

Mode 0 remains the **production default**. Do **not** introduce a second EKF implementation.

### Mode 0 — legacy (unchanged)

- Existing `system_init` / `init_euler_system_statet`.  
- Existing `yaw_at_home` and relative attitude: \(z_\psi=\mathrm{wrap}(\psi_{\mathrm{AHRS}}-\psi_{\mathrm{home}})\).  
- Existing EstimatorReference registration semantics for adapters/GT.  
- No historical attitude processing; no external XY; no added init latency.

### Architecture C1 (Modes 1 and 2) — selected

\[
x_0=y_0=0,\qquad
\phi_0=\hat\phi(t_0),\;
\theta_0=\hat\theta(t_0),\;
\psi_0=\hat\psi(t_0).
\]

- Attitude measurements in Modes 1/2 use **absolute** internal AHRS Euler (no subtract-init-heading for yaw).  
- External XY (Mode 2): \(z_{xy}=C\bigl(p^N(t)-p^N_{\mathrm{ref}}\bigr)\) with **fixed** convention \(C\); **do not** rotate by \(\hat\psi(t_0)\).  
- **No** additional navigation-frame registration estimator for the initial architecture.  
- Altitude mechanism unchanged.

**Source basis:** Prediction, visual Jacobians, landmark geometry, and public odometry already consume full state yaw. Relative-zero yaw is an **init/measurement policy**, not a process-model hard limit (`Robot_init_yaw≠0` alone is inconsistent under Mode 0 attitude updates).

**A1 superseded:** Architecture A as the Mode 2 frame/XY strategy; Mode 1 as “improved `yaw_at_home` only”; blanket rejection of Architecture C.

**Fallback:** Architecture A only if EstimatorReference / consumer compatibility for C1 cannot be made safe with localized publish-policy changes (not indicated by A1b inspection).

### Historical orientation (Modes 1–2)

- Pre-enable **AttitudeHistoryBuffer** (side-channel; does not activate EKF; independent of `PendingLatestSlots`).  
- Weighted causal local linear regression to \(t_0\) for **roll, pitch, and yaw** (unwrap + rate term; non-stationary capable).  
- Fallback: single valid sample → **same C1 convention** (diagnostic); never silently switch to Mode 0 frame semantics.  
- Do not claim removal of persistent absolute AHRS bias; biased LocalSLAM attitude is acceptable if translational navigation remains reliable.

### Independent yaw measurement noise (mandatory capability)

```yaml
Sigma_att_update: <roll/pitch σ>
Sigma_att_yaw_update: <yaw σ>   # optional; inherit Sigma_att_update if absent
```

\(R_{\mathrm{att}}=\mathrm{diag}(\sigma_{\mathrm{att}}^2,\sigma_{\mathrm{att}}^2,\sigma_{\mathrm{att,yaw}}^2)\) for **Euler** attitude updates (production path). Applies to all initialization modes. Optional `Sigma_att_yaw_update` inherits the effective `Sigma_att_update` when absent (YAML/launch). Quaternion attitude path remains isotropic in `Sigma_att_update` only (not production). **A1c implemented.**

Architectural conclusions must consider production-relevant \(\sigma_{\mathrm{att}}\approx 0.3\), not only the ultra-tight \(0.001\) profile.

### External XY measurement contract (Modes 1/2 shared init; Mode 2 aiding)

- Source-independent timestamped horizontal position; ignore Z if pose used.  
- No ROS measurement covariance; configured `Sigma_position_update_xy`.  
- No external Z, velocity, or orientation updates.  
- Full EKF gain (cross-covariances allowed).  
- Adapters outside the mathematical core. Topic presence ≠ validity.  
- **Architecture C1** preserved: \(z_{xy}=C(p^N-p^N_{\mathrm{ref}})\) with fixed convention \(C\); no \(R_z(\hat\psi_0)\).

**Mode 2 pre-enable XY history (A3 — implemented):** dedicated buffer, parallel to attitude history — does **not** activate the EKF or bypass normal ingress. Window 2 s, retention 3 s, capacity 128, min 5 samples, max latest age 0.3 s, min coverage 0.5 s. Origin at shared \(t_0\) via A2 `weighted_linear_regression_at_t0`. Topic: `geometry_msgs/PointStamped` `~/external_position_xy`. Fixed \(C=\mathrm{diag}(1,-1)\). Filter \(R=\sigma_{xy}^2 I_2\) via `Sigma_position_update_xy` (default 1.0).

**Delayed first external XY at \(t_1>t_0\):** synchronize internal and external references without teleport:

\[
z_{xy}^{L}(t)=\hat p_{xy}^{L}(t_1)+C\bigl(p_{xy}^{N}(t)-p_{xy}^{N}(t_1)\bigr).
\]

Registration sample does **not** apply a zero-innovation update. Shared-origin uncertainty documented; A3 uses configured independent \(R\) only (no augmented origin state).

### Shared historical velocity initialization (LS-INIT-A6)

Modes 1 and 2 retain navigation history from the same external XY input. When sufficient history exists at the attitude initialization epoch, both seed the velocity mean with a uniform-weight timestamp regression over up to three seconds. The fit requires at least five distinct finite samples by default, one second of span and a newest sample no more than 0.3 s old by default. Insufficient, stale or failed fits produce a diagnostic and leave the initial velocity zero. Mode 0 keeps its instant initialization.

A navigation observation describes the horizontal position of the estimator-state reference point in fixed ENU axes. For the common payload this is its dedicated AHRS origin. Observations referenced to another physical point need to be related to that origin before use. Geographic up velocity starts at zero. The estimator maps the ENU slope to its internal navigation basis with diag(1,−1,−1) and applies the initialized navigation-to-body rotation. A tilted body can therefore have nonzero internal vertical velocity. Public odometry applies its existing child-frame basis conversion. There is no additional heading registration or covariance adjustment.

Mode 1 may use navigation history at startup and then operates autonomously. Mode 2 continues its existing XY origin initialization and temporary measurement fusion under the configured handover policy. The two-second Mode 2 position-origin regression and its fallback remain separate from the three-second velocity fit. Neither mode adds external velocity or Z measurements. Uniform weighting lowers variance in steady cruise and can lag during acceleration, braking or turns. Slope uncertainty is diagnostic and assumes independent residuals.

### Operational preparation and production defaults (LS-INIT-A6b)

Reach the intended cruise altitude before enabling SLAM. Prefer approximately straight flight at constant horizontal velocity and at least three seconds of valid navigation history. Fixed wing can initialize while flying at cruise speed. Acceleration, braking and coordinated turns can bias the historical slope toward past motion. These preparation practices define the normal operating condition and add no runtime readiness gate.

Mode 1 enters autonomous estimation immediately after enable. Mode 2 defaults to three additional seconds of external XY aiding, measured from the initialization epoch. Explicit experimental durations remain configurable. The shared historical velocity fit and its zero-velocity fallback remain the normal behavior in both historical modes.

### Mode 2 lifecycle and handover (A4 — implemented)

Production config accepts all three modes. Additional parameters:

```yaml
Initialization_handover_policy: "fixed_duration"   # or "external_command"
Initialization_aiding_duration_s: 3.0              # acquisition-time from t0
```

Lifecycle (worker-owned): not initialized → aided preparation (`external_xy_aiding_active_`) → handover completed → GPS-denied (aiding permanently off for the epoch). Estimator enable/disable remains independent.

**Cutoff (acquisition / EKF state-time domain, not wall clock):**

- `fixed_duration`: \(t_{\mathrm{cut}}=t_0+T_{\mathrm{aiding}}\) established at init.
- `external_command` / early terminate: `~/handover` (`std_srvs/Trigger`) latches cutoff at current state time on the worker; acceptance ≠ completion; idempotent; never extends an earlier cut.
- Enforce \(\mathrm{meas\_ns}\ge t_{\mathrm{cut}}\) **before** any XY fuse or XY state-time commit; post-handover observes short-circuit when aiding inactive.
- Pause/resume does not restart the aiding window or clear a latched cut; reset starts a new epoch.

**Readiness (minimal):** `origin_ready ∧ fused_count>0`. Expiry/command with zero fused updates → degraded preparation flag; estimation continues. No observability estimator. Auto handover on confirmed source loss deferred (no PX4 validity in LocalSLAM).

**Status:** sparse `Mode2 status` logs with mode, origin, aiding, handover, ready/degraded, recv/fused/rejected_post_cut, \(t_0\), \(t_{\mathrm{cut}}\), last fused timestamp.

### Initialization epoch timestamp (A5d — all modes)

- On each successful EKF initialization (new `epoch_id`), emit **one** diagnostic:

  `Initialization status event=initialization_epoch mode=<…> init=1 epoch_id=<n> session_id=<uuid> t0_ns=<acquisition_ns>`

- `t0_ns` is the **acquisition-time** stamp of the initializing attitude sample (`data_acquisition_time` / `latch_authoritative_state_time_after_init`), identical semantics to Mode 2 `aiding_begin` `t0_ns`.
- Mode 1 `Mode1 C1 init` logs also include `t0_ns=` for backward-compatible grep.
- Pause/resume does **not** re-emit; reset + re-init emits a new `epoch_id` and `t0_ns`.

### Offline evaluation / recording (A5c–A5d)

- `gt.csv` from `GT_topic` is **already public**; evaluators must not re-apply `EstimatorReference` rotation.
- `a3c_record_trajectories` exports **primary monotonic acquisition segment** + `*_segments.json` sidecar; raw concat preserved in NPZ (`gt_concat` / `odom_concat`).
- Clock reset: backward step **> 0.5 s** starts a new segment; never globally sort across resets.
- Post-preparation metrics: \(t_{\mathrm{eval}}=t_0+10\) s with authoritative `t0_ns` from logs when present; else documented heuristic + sensitivity.
- Odometry vs GT: **linear interpolation** at odom timestamps; bracket gap ≤ **0.15 s**; reject across segment boundaries and outside GT coverage; GT path length integrated independently on monotonic GT.

### ROS control semantics

| Operation | Semantics |
|-----------|-----------|
| `~/enable` true | Activate / resume estimation |
| `~/enable` false | Pause (does not restart history init, aiding epoch, or post-handover aiding) |
| `~/reset` | New estimator epoch; clear aiding/history/handover epoch state |
| `~/handover` | Permanently terminate external XY aiding for the current epoch (Mode 2) |

Mode 2 publishes valid estimates and runs vision during preparation. Handover never resets state, covariance, landmarks, tracks, or frame.

### Public reference semantics

- **Mode 0:** Existing EstimatorReference `yaw_at_home` / `yaw_enu_equivalent` registration for init-relative odom.  
- **Modes 1/2:** Prevent double application of init-heading rotation (publish identity registration and/or an explicit nav-frame kind flag). Document C1 public parent as AHRS-yaw-referenced local, not geographic ENU.

### Standalone Webots

Existing Webots GPS `PointStamped` remains the preferred adapter basis for Mode 2 XY; simulated noise ≠ filter \(\sigma\); GT streams remain separate. No PX4 required for development.

### Implementation sequence

1. **A1c** — Independent yaw measurement noise (+ focused tests) — **done**  
2. **A2** — Mode 0 preserve + Mode 1 + shared Mode 1/2 C1 foundation + pre-enable attitude history — **done**  
3. **A2v** — Mode 1 Webots smoke — **done**  
4. **A3** — External XY ingress, pre-enable XY history, origin regression / delayed \(t_1\) policy under C1 — **done**  
5. **A4** — Mode 2 lifecycle + handover — **done**  
6. **A5–A5d** — Webots operational validation + offline eval integrity (Plot2 cross-check, segment sanitization, `t0_ns`, interpolation) — **A5d infrastructure done**  
7. UAV Accelerator integration / matched rosbag benchmarking after **authoritative `t0_ns` on recorded campaigns** (re-flight or log re-parse not required for B/C geometry on A5 tapes)  

## Consequences

- Minimal invasive surface for C1: init branch, attitude \(z_\psi\) gate, history/regression, reference publish policy, XY update + aiding gate.  
- Prediction/visual/landmark stacks expected to remain unchanged for the convention shift.  
- Honest limitation: neither Mode 1 history nor Mode 2 XY is marketed as an AHRS absolute-bias calibrator; success is **post-handover translational** performance.  
- `PAR.GPS_update` remains unused legacy; new aiding must not silently overload that flag.

## Non-goals

GlobalSLAM changes; permanent XY aiding; automatic aiding reactivation; estimator reset or frame transform at handover; ROS covariance requirement; stationary-UAV assumption; GT as operational input; PX4 dependency in core; mandatory heading-bias state; mandatory registration estimator; separate EKF implementations.

## Changelog

| Rev | Change |
|-----|--------|
| A1 | Three modes; Arch. A for XY; post-enable history; Mode 1 yaw-at-home focus |
| A1b | Arch. **C1** for Modes 1/2; complete orientation into EKF; pre-enable attitude history; A1c yaw \(R\); shared Mode 1/2 state; EstimatorReference anti-double-rotate; Arch. A demoted to fallback |
| A1c | `Sigma_att_yaw_update` + Euler \(R\) diag; Mode 2 XY history policy documented for A3 |
| **A2** | Mode 1 C1: pre-enable attitude history, orientation regression, absolute attitude meas, EstimatorReference identity registration; Mode 2 still rejected at config |
| **A2v** | Mode 1 Webots smoke: historical init `fallback=0`, identity EstimatorReference |
| **A3** | External XY `PointStamped`, history/origin/delayed \(t_1\), EKF \(x_{7,8}\) update, Webots provider; Mode 2 production activation still A4-gated |
| **A4** | Ungate `navigation_aided`; fixed_duration / external_command handover; acquisition-time cutoff; `~/handover`; Mode2 status; pause/reset isolation; Webots Mode2 smoke PASS |
| **A5d** | All-mode `initialization_epoch` `t0_ns` diagnostic; recorder segment export; eval GT interpolation + `t0` log parse |