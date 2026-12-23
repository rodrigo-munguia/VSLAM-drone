# NAM-DESIGN-001 — Navigation-Aided Mapper Technical Design

**Project:** VSLAM-drone (EKF-MonoSLAM-Range-To-Base)  
**Parent architecture:** ADR-ATP-001 — Modular Aerial Target Perception Architecture  
**Version:** 0.48  
**Date:** 2026-12-22  
**Status:** Living technical design — bounded continuous local mapping + accepted init baseline

---

## 1. Purpose and document status

This document establishes the initial technical design of the Navigation-Aided Mapper (NAM).

NAM is an independent perception module introduced as part of the Aerial Target Perception architecture defined in ADR-ATP-001.

The document consolidates the initial design discussions, mathematical considerations, architectural decisions, implementation preferences and identified technical challenges.

It shall serve as the technical basis for incremental implementation and experimental validation.

Unlike an accepted architecture decision record, this document is intentionally evolutionary. Its technical decisions, algorithms and configuration recommendations may be revised as implementation progresses and experimental evidence becomes available.

Changes should be motivated by demonstrated requirements, identified limitations or measurable improvements rather than speculative complexity.

## 2. Module objectives

NAM shall reconstruct the metric spatial structure of a static environment using monocular visual observations and externally supplied navigation measurements.

The initial application is to provide environmental landmarks suitable for local terrain inference and spatial localization of a moving ground target.

Nevertheless, NAM shall remain a generic navigation-aided mapping module, independent of target semantics and specific downstream applications.

Its principal objectives are:

- Produce reliable metric Cartesian environmental landmarks.
- Maintain a bounded local map suitable for real-time operation.
- Exploit external navigation information for landmark initialization, refinement and association.
- Exclude potentially dynamic image regions from static mapping.
- Preserve useful landmarks during temporary occlusions and short-term departures from the camera field of view.
- Provide meaningful landmark uncertainty and quality information.
- Reuse suitable existing VSLAM-drone algorithms without introducing unnecessary dependencies on existing SLAM estimators.
- Support standalone simulation, recorded-data replay and eventual embedded execution.

## 3. Relationship with existing VSLAM-drone modules

### 3.1 Independent development strategy

NAM shall be developed independently from scratch through small incremental implementation slices.

Existing LocalSLAM and GlobalSLAM implementations shall serve as technical references. Decisions concerning direct reuse, adaptation or independent implementation shall be made individually during each development iteration.

Do not copy the existing LocalSLAM estimator as the starting point for NAM.

A comprehensive refactoring of LocalSLAM or GlobalSLAM is not required and is not a prerequisite for NAM implementation.

Existing validated SLAM behavior shall be preserved.

### 3.2 Module ownership

NAM shall be implemented independently of LocalSLAM and GlobalSLAM.

It shall own its:

- Estimator state and covariance.
- Visual feature-management machinery.
- Landmark initialization and refinement policies.
- Map-management policy.
- Configuration.
- Execution lifecycle.
- Diagnostics and output interfaces.

NAM may reuse mathematical formulations and software components from existing VSLAM-drone modules, particularly:

- Free-motion kinematic propagation.
- External navigation measurement updates.
- Camera projection and distortion models.
- Sensor extrinsic transformations.
- Landmark initialization and covariance augmentation.
- Visual measurement models and Jacobians.
- Predicted landmark projection.
- Appearance-based landmark association.
- Spatially distributed feature selection.
- Measurement-time processing.
- Visualization and diagnostic infrastructure.

Reusable code boundaries were surveyed in [NAM-A1](../evidence/nam-a1/REPORT.md). Subsequent slices decide reuse case by case.

### 3.3 Source organization and coding style

Package and source layout shall follow existing VSLAM-drone conventions where appropriate:

- ament C++ package under `src/nam/`.
- Functionality-oriented source files under `src/nam/src/` (headers colocated with sources, matching LocalSLAM practice).
- Focused `ament_add_gtest` fixtures under `src/nam/test/`.
- ROS-independent mathematical core target `nam_core` before any ROS adapter.

Future implementation shall prioritize human-readable mathematical code:

- Clear variable and function names.
- Recognizable matrix and vector operations.
- Documented state dimensions, ordering, units and reference frames.
- Comments that explain intent, assumptions, approximations and covariance semantics.
- Straightforward implementations over premature abstraction, inheritance frameworks or template-heavy shared estimators.

Avoid premature shared-component extraction. Source-file organization shall evolve incrementally as responsibilities are implemented.

## 4. Initial operating assumptions

The initial implementation assumes:

- A calibrated monocular camera.
- A predominantly downward-facing camera configuration for aerial experimentation.
- Externally available position and attitude measurements.
- Optional external altitude and velocity measurements.
- Optional rangefinder measurements.
- Known sensor extrinsic transformations.
- Predominantly static environmental structure.
- Optional timestamped image exclusion masks.
- Sufficient environmental texture for visual feature tracking.

The navigation solution may contain measurement noise, biases and temporal correlations.

NAM shall not require GPS as a specific navigation technology.

Future navigation sources may include SLAM-based localization or other externally supplied navigation estimates.

## 5. Internal architecture

NAM shall initially consist of the following logical components:

1. Sensor processing and temporal association.
2. Navigation-state propagation and external measurement updates.
3. Hybrid visual front end.
4. Candidate feature management.
5. Landmark initialization.
6. Augmented-state EKF.
7. Bounded map management.
8. Map publication and diagnostics.

These components are logical software responsibilities and do not necessarily correspond to separate ROS 2 nodes or processes.

The principal information flow is:

    Camera images + optional masks
                 |
                 v
         Hybrid visual front end
                 |
                 v
        Candidate / track management
                 |
                 v
         Landmark initialization
                 |
                 v
    Navigation --> Augmented-state EKF
                 |
                 v
          Bounded map management
                 |
                 v
        Metric environmental map

The estimator also provides predicted landmark projections and associated uncertainty to the visual front end for selective landmark recovery.

Range information may optionally assist landmark initialization and geometric validation.

## 6. Navigation-state estimation

### 6.1 Estimator formulation and navigation state (NAM-A2a.1)

NAM shall use a **conventional direct-state EKF**, not an error-state EKF.

The navigation state contains **13 physical scalars** (no unused compatibility slot):

    x_R = [q_WB(4), omega_B(3), p_W(3), v(3)]

| Indices | Variable | Units |
|---|---|---|
| 0–3 | Unit quaternion attitude `q_WB` (scalar-first Hamilton) | — |
| 4–6 | Body angular velocity | rad/s |
| 7–9 | Navigation-frame position | m |
| 10–12 | World-frame linear velocity `v_W` | m/s |

Future Cartesian landmarks augment the covariance to `(13 + 3N) × (13 + 3N)`.

Do not introduce multiplicative error-state machinery, separate nominal/error representations, 3-D attitude-error covariance, injection/reset, IMU biases or inertial mechanization.

Quaternion multiplication and exponential maps for nominal rotation operations do not imply an error-state estimator.

**Quaternion conventions**

- Storage: `q = [qw, qx, qy, qz]^T`, identity `[1,0,0,0]^T`.
- Direction: `q_WB` rotates body → world: `v_W = R_WB(q_WB) v_B`.
- Composition: `R(q1 ⊗ q2) = R(q1) R(q2)`; body-frame increments use right composition `q_new = q_old ⊗ delta_q`.
- Sign: `q` and `-q` are the same rotation; no unconditional sign canonicalization.
- Frames: world ENU (`p_W`, `v_W`), body FLU (`ω_B`), camera ROS optical (when introduced).

**Nominal free-motion model (NAM-A2a.2)**

Continuous-time deterministic kinematics:

    q̇ = ½ q ⊗ [0, ω_B]
    ω̇_B = −λ_ω ω_B
    ṗ_W = v_W
    v̇_W = −λ_v v_W

Isotropic damping coefficients `λ_ω`, `λ_v` [1/s] (`λ = 1/τ`), independently configurable, default **zero** (undamped). Closed-form discrete transition uses `decay = e^{−λ dt}` and `integrated_decay = −expm1(−λ dt)/λ` (exact `dt` at `λ = 0`):

    q⁺ = normalize(q⁻ ⊗ Exp_q(a_ω ω⁻))
    ω⁺ = d_ω ω⁻
    p⁺ = p⁻ + a_v v⁻
    v⁺ = d_v v⁻

All terms use the **original prior**. Attitude closed form is exact under isotropic angular damping (ω axis fixed). World-frame `v_W` implies position propagation is attitude-independent (intentional departure from LocalSLAM body-frame velocity).

**Quaternion normalization in the transition:** accept normalizable priors; compose then normalize; reject invalid norms without silent identity; do not unconditionally canonicalize sign.

**Analytical discrete transition Jacobian (NAM-A2a.3)**

`F = ∂f/∂x⁻` (13×13) of the actual `predict_navigation_state`, evaluated at the **original prior**:

    F = [ F_qq   F_qω    0     0  ]
        [  0    d_ω I3   0     0  ]
        [  0      0     I3  a_v I3]
        [  0      0      0   d_v I3]

with `φ = a_ω ω⁻`, `r = Exp_q(φ)`, `u = q⁻ ⊗ r`, and

    F_qq = J_norm(u) R_mult(r)
    F_qω = a_ω J_norm(u) L(q⁻) J_exp(φ)

`L`/`R_mult` are Hamilton left/right multiplication matrices; `J_exp` differentiates the implemented `quat_exp_map` (same small-angle branch + final normalize); `J_norm` is evaluated at the unnormalized product `u`. Translational blocks are attitude-independent by construction. At `dt = 0` with a unit prior, `F_qq = I − qqᵀ` (not `I4`). Direct-state additive FD is the verification convention.

**Six-input acceleration process noise (NAM-A2a.4a)**

Piecewise-constant disturbance `n = [α_B, a_W]` (6-D; body FLU rad/s², world ENU m/s²). Nominal expectation zero; independent between prediction intervals. Continuous model adds `ω̇ = −λ_ω ω + α_B`, `v̇ = −λ_v v + a_W`. Discrete acceleration-driven transition uses `b(λ,dt) = [dt − a(λ,dt)]/λ` with `b(0,dt)=½ dt²` (stable small-`λdt` series) and

    φ = a_ω ω⁻ + b_ω α_B,   q⁺ = normalize(q⁻ ⊗ Exp_q(φ))
    ω⁺ = d_ω ω⁻ + a_ω α_B
    p⁺ = p⁻ + a_v v⁻ + b_v a_W,   v⁺ = d_v v⁻ + a_v a_W

Attitude `φ` is exact for constant-axis rotation and recovers the nominal map at `α=0`; for nonparallel `ω,α` it is an accepted short-interval approximation (characterized, not a Magnus integrator). Analytical `G = ∂f/∂n|_{n=0}` (13×6) at the original prior:

    G = [ G_qα   0 ;  a_ω I  0 ;  0  b_v I ;  0  a_v I ]
    G_qα = b_ω J_norm(u) L(q⁻) J_exp(φ₀),  φ₀ = a_ω ω⁻

`Q_n = blkdiag(σ_α² I3, σ_a² I3)` (std-devs, not spectral densities; mathematical defaults zero). Induced `Q_d = G Q_n Gᵀ` (rank ≤ 6, preserves process cross-covariances, quaternion tangent). Accumulated uncertainty depends on prediction interval (`Var(Δv) = σ_a² T dt` undamped); no stochastic substep invariance claimed.

**Integrated navigation prediction (NAM-A2a.4b)**

Minimal ROS-independent `NavigationFilter` owns `x` (13) and `P` (13×13), motion and noise configuration, and initialization status. Mathematical initialization validates dimension/finiteness/symmetry/PSD, then applies `normalize_quaternion_state_covariance` atomically. Integrated prediction:

    x⁺ = f_nominal(x⁻, dt)
    P⁺ = F(x⁻) P⁻ F(x⁻)ᵀ + Q_d(x⁻)

`F` and `Q_d` are always evaluated at the original prior; the predicted state is never substituted. No second quaternion covariance-normalization after prediction (`F`/`G` already include it). Optional `P ← ½(P+Pᵀ)` removes FP asymmetry only. Estimator `predict(0)` is a no-op; mathematical `F(0)` remains the quaternion projector. Rejected init/predict leave the previous estimate unchanged.

**Covariance normalization**

Additive direct-state corrections require first-order quaternion normalization of the full covariance:

    P_qq' = J_q P_qq J_qᵀ,  P_qr' = J_q P_qr,  P_rq' = (P_qr')ᵀ,  P_rr' unchanged

with `J_q = ∂(q/||q||)/∂q` at the original quaternion. Positive-semidefinite (radially rank-deficient) quaternion covariance is acceptable; do not add arbitrary diagonal regularization. Used at mathematical initialization and future additive measurement corrections — not after each prediction.

**Common EKF correction and world-frame position updates (NAM-A2a.5a)**

Conventional additive correction on the owned navigation estimate:

    innovation = z − h(x⁻)
    S = H P⁻ Hᵀ + R
    K via numerical solve of S (no explicit inverse)
    x_raw = x⁻ + K · innovation
    P_raw = (I−KH) P⁻ (I−KH)ᵀ + K R Kᵀ   (Joseph)
    commit normalize_quaternion_state_covariance(x_raw, P_raw)

`H` and `h` are evaluated at the original prior. Full-state correction is intentional: position measurements may update attitude/velocity through cross-correlations. Every accepted additive correction normalizes the quaternion and transforms the complete covariance (including cross-blocks) at the raw corrected quaternion.

World-frame XY (`h=[p_x,p_y]`, `H` 2×13) and XYZ (`h=p_W`, `H` 3×13) interfaces accept full symmetric positive-definite `R` in m². No coordinate conversion, datum alignment or lever-arm. Do not fuse the same observation through both XY and XYZ. Optional NIS gating (`innovationᵀ S⁻¹ innovation`) is disabled by default; reject when `NIS > threshold` (equality accepted). External filtered navigation may be temporally correlated — the independent-measurement approximation is accepted initially; operational `R` tuning remains deferred.

**Altitude and world-frame velocity updates (NAM-A2a.5b)**

Scalar altitude `z_h = p_W,z` with explicit variance `R_h` [m²]; ENU positive-up; no internal altitude-home latching or sensor datum conversion. Three-dimensional world-frame velocity `z_v = v_W` with full PD `R_v` [m²/s²]; observation model independent of attitude (intentional departure from LocalSLAM body-frame velocity). Both reuse `apply_measurement_correction`. External velocity aiding is optional. Avoid duplicate fusion of overlapping altitude and XYZ-Z. Independent-measurement approximation retained.

**Quaternion attitude measurement (NAM-A2a.5c)**

External measured `q_measured_WB` (scalar-first Hamilton, body→world) with full PD local angular covariance `R_theta` [rad²] under right composition `q_noisy = q_meas ⊗ Exp(δθ)`. Fixed prior reference `q_ref`; observation `z_theta = 2 E q_rel` with `q_rel = conjugate(q_ref) ⊗ q_meas_aligned`; `h_theta(x; q_ref) = 2 E L(conjugate(q_ref)) normalize(q_WB)`; `H_theta = [2 E L(conjugate(q_ref)) J_norm(q_prior), 0]`. Observation covariance `R_obs = T R_theta Tᵀ` with `T = s I + [r]_×`. Additive full-state Joseph correction via existing `apply_measurement_correction` — not error-state / multiplicative. Sign ambiguity near 180° rejected. Local approximation; large-angle limitations characterized. LocalSLAM AHRS external contract: ROS `Imu` XYZW body→ENU; pure conversions `quaternion_from_ros_xyzw` / `quaternion_from_ros_rpy` and Euler-variance→`R_theta` via ZYX body-rate map. Deferred adapter concerns: Mode-0 `yaw_at_home`, LocalSLAM `D` internal Euler path, Imu covariance→`R`, timestamps, operational σ.

**Navigation initialization from external measurements (NAM-A2a.6a)**

Direct construction of `x_R` and block-diagonal `P` from required attitude (`q_WB`, `R_theta` [rad²]) and complete position (XYZ or XY+altitude), with optional world-frame velocity. Unobserved `ω_B=0` and (if absent) `v_W=0` use explicitly configured positive PD covariances — zero estimates are not zero-rate measurements. Quaternion covariance `P_qq = B R_theta Bᵀ` with `B = L(q) J_exp(0)` (right-composed). Preserves external ENU/FLU alignment — no yaw/alt/origin latch. Candidate build then commit via existing `NavigationFilter::initialize`; init measurements are not auto-fused again. Assumes caller-coherent epoch; no async buffering yet. Default config is invalid (no silent overconfident zeros). Independence between attitude/ω/position/velocity blocks and between XY and altitude when using the split path.

**Configuration foundation (NAM-A2a.6b0)**

Follow LocalSLAM/GlobalSLAM ROS 2 parameter YAML conventions (`ros__parameters`, Pascal_Snake) via `src/nam/config/nam_params.yaml`. Typed `NamConfig` maps to existing `MotionModelConfig`, `AccelerationNoiseConfig`, `NavigationInitializationConfig`, and `InnovationGatingConfig`. Measurement defaults are axis stddevs squared once into diagonal `R`; full correlated `R` APIs remain. Gating disabled by default. Nominal attitude correction frequency `Attitude_update_frequency_Hz = 50` (operational default — not AHRS rate, not prediction rate). **Provisional simulation-validated process noise (NAM-A2b.6b):** `Sigma_accel = 4.0` m/s², `Sigma_alpha = 0.25` rad/s², `Lambda_v = Lambda_omega = 0` — common MC/FW × rigid/stabilized profile; **not** real-flight calibrated. Measurement/init σ values remain provisional/uncalibrated and were not retuned in A2b.6b. File→ROS `declare_parameter` loading implemented in A2a.6c (`nam_ros`); `nam_core` stays ROS-free. Permanent rule: future slices must assess new operational parameters for config exposure (not every numerical tolerance).

**Chronological temporal orchestration (NAM-A2a.6b1)**

ROS-independent `NavigationProcessor` exclusively owns a `NavigationFilter` plus an authoritative estimator clock `t_filter` (signed 64-bit nanosecond acquisition timestamps). Callers supply chronologically ordered timestamped measurements and a coherent initialization set; init epoch sets `t_filter` without re-fusing init observations. Measurement-driven prediction: newer stamps `predict(dt)` then correct; same-stamp correct only; late (`stamp < t_filter`) reject; chronological watermark may rise on skipped observations while leaving `t_filter` unchanged. Skipped frequency-limited and disabled-velocity observations never predict. Explicit `R` takes precedence over configured defaults; invalid supplied `R` rejects without fallback. Measurement-specific gating and `Velocity_aiding_enable` consumed from `NamConfig`. Successful prediction commits the new epoch even if the subsequent correction is gated or fails. Existing six-input acceleration process-noise semantics unchanged — disturbances independent per positive-duration prediction interval; no frequency scaling or background prediction. LocalSLAM timing is technical reference only.

**Generic per-modality measurement scheduling (NAM-A2a.6b1b)**

Shared phase-preserving `MeasurementScheduler` (generalized from the validated attitude scheduler) with **independent scheduling state** per modality (attitude, XY, XYZ, altitude, world velocity). Configured frequency is a nominal maximum average selection rate on acquisition time — not native sensor rate, not prediction rate, not enable/disable. `0 Hz` = explicit unlimited mode. Defaults: attitude **50 Hz**; other modalities **unlimited**. Frequency selection precedes prediction; rate-limited observations never predict or correct. Invalid payloads do not consume schedule opportunities; gated selected observations do. **Permanent execution-speed independence:** mathematical prediction and frequency selection use only acquisition timestamps (or future externally supplied logical time for buffering eligibility) — never wall-clock. Compatible with deterministic simulation, accelerated bag replay, Webots, and hardware given identical admitted observations and order. Nominal scheduler periods are rounded to integer nanoseconds (`llround`); non-integer-ns frequencies introduce a small approximation.

**Bounded asynchronous measurement buffering (NAM-A2a.6b2a)**

Independent ROS-free `NavigationMeasurementBuffer` accepts observations in nonchronological arrival order and releases them chronologically into the existing `NavigationProcessor`. Primary ordering key is acquisition timestamp; equal-timestamp ties use stable insertion order (not measurement-type priority). Explicit `MeasurementIdentity{source_id, observation_id}` supports pending duplicate detection and identity-conflict rejection; the finalized watermark prevents re-delivery at a released stamp without unbounded identity history. Configurable acquisition-time reordering tolerance `Measurement_reorder_window_ms` (internal ns) yields monotonic inclusive finalized frontier `t_watermark = max(prev, t_latest − τ)`; stamp ≤ watermark is finalized. Explicit `advance_watermark` and nonterminal `flush` (finalize through latest admitted) support inactive streams and deterministic teardown. Overflow **rejects new** admissions (no silent eviction). Buffer watermark ≠ estimator clock — admit/advance/flush/reject never predict. Provisional defaults: **40 ms** reorder window, capacity **256** (not flight-tuned). LocalSLAM buffering remains technical reference only.

**Historical quaternion attitude math (NAM-A2a.6b2b.1a)**

Independent ROS-free kernel `estimate_historical_attitude`: causal window about explicit \(t_0\); fixed newest-in-window reference quaternion; principal `Log_q` / local right-composed \(\phi\); exponential recency-weighted linear regression \(\phi_i=\phi_0+s_\phi\tau_i\); reconstruct \(q(t_0)=q_{\mathrm{ref}}\otimes\mathrm{Exp}_q(\phi_0)\). Explicit readiness (min samples/span, max age) and geometry rejection — **no** silent instantaneous fallback. Fitted local slope is **diagnostic only**; \(\omega_B\) remains zero under the existing init policy. No calibrated regression \(P_{qq}\). Configuration: `Initialization_attitude_history_*` (+ provisional max relative rotation). Collector / lifecycle deferred.

**Historical position / linear-velocity math (NAM-A2a.6b2b.1b)**

Independent ROS-free kernels `estimate_historical_position_xyz`, `estimate_historical_position_xy`, `estimate_historical_altitude`, and split assembly `estimate_historical_position_xy_altitude`. Causal window about explicit \(t_0\); constant-world-velocity model \(p_i=p_0+v_0\tau_i\) with uniform weights via the existing WLS utility; intercept → \(p_W(t_0)\), slope → \(v_W(t_0)\) in world ENU (positive-up altitude). Paths: complete XYZ, or independent XY + ENU-Z altitude with distinguishable partial validity — **no** silent fabrication of missing components, **no** body-frame velocity conversion, **no** origin latch. Independent of `Velocity_aiding_enable`. Residual RMS is diagnostic only — no calibrated regression covariance / sample-count reduction. Shared provisional readiness: `Initialization_position_history_*`. Newest-sample numerical centering for large world coordinates. Checked split assembly: `try_assemble_complete` (invalid complete results cannot silently become zero vectors).

**Bounded historical measurement collection (NAM-A2a.6b2b.2)**

Independent ROS-free `HistoricalNavigationCollector` consumes chronologically released observations from `NavigationMeasurementBuffer` (no second reorderer). Independent bounded deques for attitude / XYZ / XY / altitude; native-rate attitude retention (no `AttitudeScheduler`); acquisition-time pruning using a monotonic collection reference; configurable capacities with oldest-first eviction and explicit diagnostics. One authoritative `source_id` per stream. Explicit `evaluate_readiness(candidate, path, finalized_frontier)` reuses existing historical kernels; narrow supported domain is the current collection reference epoch with `candidate ≤ finalized_frontier`. Readiness does **not** activate an estimator. Optional latest direct velocity retained only when `Velocity_aiding_enable` (no fusion with historical velocity). Capacities: `Initialization_attitude_history_max_samples` (512), `Initialization_position_history_max_samples` (256, per stream).

**Integrated historical initialization lifecycle (NAM-A2a.6b2b.3)**

`NavigationLifecycle` owns buffer + collector + `NavigationProcessor`. Modes: `Initialization_mode` 0 instantaneous / 1 historical (shipped default); `Position_initialization_mode` 0 XYZ / 1 XY+altitude (shipped default). Pre-activation native-rate collection; explicit `request_activation()` with pending until complete readiness; activation does **not** flush the buffer (amended in A2a.6c: a flush would prematurely finalize epochs still inside the reorder window) — init commits at the already-finalized frontier or on a later released batch; callers needing deterministic delivery (replay/tests) call `flush()`/`advance_watermark()` explicitly. Historical state: fitted \(q\), \(\omega_B=0\), intercept \(p_W\), slope \(v_W\); block-diagonal \(P\) from configured historical stddevs (reuse `B(q)R_\theta B^\top`); no sample-count reduction. Historical velocity independent of `Velocity_aiding_enable`. Instantaneous Mode 0 uses sync tolerance `Initialization_sync_tolerance_ms` (40 ms provisional). Commit via `NavigationProcessor::initialize` / `initialize_from_estimate`. Post-init: ordinary processing only for \(t>t_0\) and active position path; attitude scheduler anchored at \(t_0\) (default 50 Hz). Historical storage released after init.

**ROS 2 navigation adapter (NAM-A2a.6c)**

`nam_core` stays ROS-free; the same package adds `nam_ros` (parameters, conversions, odometry output, `NamNode`) and the `nam_node` executable. Decisions:

- **Parameters:** every operational `nam_params.yaml` key is declared with typed `ShippedDefaults()` values, read once, validated with `validate_nam_config` — invalid values are **rejected, never clamped** (node construction fails). Adapter keys (frames, topics, policies) are declared alongside. All keys are **immutable at runtime** (`add_on_set_parameters_callback` rejects them; `use_sim_time` is unaffected).
- **Frames:** world `odom` (or `map`), body FLU `base_link`. Imu header = body frame; positions, altitude and velocity = world frame. Empty `frame_id` is compatible (`Empty_frame_policy: allow`).
- **Time and identity:** acquisition time = `header.stamp` as int64 ns; callback time is never used. `MeasurementIdentity{source, stamp_ns}` — one observation per (source, stamp); republished stamps are buffer duplicates.
- **Inputs:** `/payload/imu` (Imu; `orientation_covariance[0] == -1` rejected), `/EKFslam/external_position_xy` (PointStamped, z ignored) or `/EKFslam/external_position_xyz` (path mode 0), altitude, and optional `/nam/velocity_world` (TwistWithCovarianceStamped, **world-frame** linear velocity, only when `Velocity_aiding_enable`). Only the active position path is subscribed.
- **Altitude:** navigation Z only — `mavros_msgs/Altitude.relative` (`Altitude_source: mavros_relative`, when built with mavros_msgs) or `geometry_msgs/PointStamped.z` on `/EKFslam/navigation_altitude` (documented fallback). A rangefinder (`bottom_clearance`, terrain) is never used as navigation Z.
- **Covariance policy:** `configured` (default) uses NamConfig \(\sigma^2\); `message` uses message covariance only when finite, symmetric and positive definite, otherwise falls back (counted).
- **Output:** `nav_msgs/Odometry` with pose \(p_W, q_{WB}\) (ROS XYZW), twist \(v_B=R_{WB}^\top v_W\), \(\omega_B\). Pose rotation covariance is about world axes via \(A_q=4R_{WB}B(q)^\top/\|q\|\); twist \(J_{v_B,q}=[v_B]_\times\,4B^\top/\|q\|\); both \(J P J^\top\), FD-verified. Published only when initialized and only after a committed estimator change (init, accepted correction, advanced clock).
- **Lifecycle interface:** `std_srvs/SetBool` `/nam/enable` — `true` → `request_activation()` (success for AcceptedPending / InitializedNow / AlreadyInitialized); `false` reports unsupported (no disable/reset). `/nam/lifecycle_state` (UInt8, transient-local): 0 Collecting, 1 ActivationPending, 2 Initialized.
- **Threading and watermark:** single-threaded executor; all callbacks in one MutuallyExclusive group. Watermark is acquisition-driven only (no timer, no activation flush).
- **Clock:** `use_sim_time` via standard ROS; any backward clock jump latches a fault and further sensor input / activation is rejected with a warning (no automatic reset).
- **Diagnostics:** per-modality counters (conversion rejects by cause, buffer duplicate/late/overflow, clock-fault rejects, message-covariance fallbacks).

**Deferred:** operational noise/latency tuning; historical-state rollback; delayed-measurement compensation; camera-time pose association; historical pose buffer.

Navigation propagation shall provide a temporally consistent camera pose at image acquisition time.

**Evidence-based refinement (NAM-A1):** the discrete propagation Jacobian shall correspond to the actual nominal discrete transition and be evaluated at the appropriate **prior** state. Process-noise semantics and units shall be explicitly established and validated before selecting NAM defaults. Do not reuse LocalSLAM's Euler Jacobian assembly verbatim without that verification.

### 6.2 External navigation measurements

The navigation state may receive asynchronous external updates for:

- Position.
- Attitude.
- Altitude.
- Linear velocity, when available.

Existing LocalSLAM measurement-update formulations should be reused where technically appropriate.

The treatment of external navigation measurements shall account for their actual semantics. In particular, already-filtered flight-controller navigation outputs shall not automatically be assumed to constitute independent measurements over time.

**Evidence-based refinement (NAM-A1):** navigation measurement sources, reference frames and altitude datum semantics shall be explicit. Sensor height relative to origin, world altitude and range above terrain are distinct quantities. Cross-modality correlation of filtered navigation samples shall be assessed before treating upstream solutions as white observation noise.

### 6.3 Alternative navigation input

The architecture should permit future operation using directly supplied camera poses and associated uncertainty without requiring the internal kinematic navigation filter.

The initial implementation may prioritize the internal navigation-state propagation approach.

## 7. Augmented-state estimation architecture

### 7.1 Baseline estimator

NAM shall initially use a single augmented-state Extended Kalman Filter maintaining the navigation state and a bounded collection of static landmarks.

The conceptual state is:

    x = [x_R, m_1, m_2, ..., m_N]

where:

- x_R is the navigation state.
- m_i is the Cartesian position of landmark i.
- N is the current number of initialized landmarks.

The full covariance shall preserve:

- Navigation-state uncertainty.
- Individual landmark uncertainty.
- Navigation–landmark cross-correlations.
- Landmark–landmark cross-correlations.

### 7.2 Motivation

A fully correlated estimator is particularly useful for:

- Predicting landmark image positions.
- Determining statistically meaningful landmark recovery regions.
- Preserving common navigation-induced errors.
- Refining correlated landmarks following external navigation updates.
- Maintaining a better-characterized local environmental map.

Independent landmark filter banks were considered as an alternative.

However, given the intended bounded map size, the computational advantages of independent filters do not currently justify discarding the full covariance representation.

Independent filters and reduced-correlation approximations remain possible future alternatives if computational limitations are demonstrated.

### 7.3 Landmark capacity

The maximum number of initialized landmarks shall be configurable.

The initial reference configuration shall maintain approximately 100 landmarks.

This budget includes:

- Actively tracked landmarks.
- Temporarily masked or occluded landmarks.
- Recently out-of-view landmarks.
- Landmarks awaiting selective recovery.

Candidate visual tracks outside the EKF are not included in this budget.

The value of 100 is an initial engineering choice, not a validated optimal map size.

### 7.4 Landmark parameterization

Persistent landmarks shall initially use a three-dimensional Cartesian representation:

    m_i = [x_i, y_i, z_i]

The classical six-state inverse-depth representation is not selected for the initial implementation.

Cartesian landmarks are preferred because:

- Delayed triangulation can provide sufficiently informative initial depth estimates.
- Range information may optionally assist initialization.
- Only three augmented states are required per landmark.
- Cartesian coordinates are directly usable by downstream terrain-estimation modules.
- The resulting estimator is computationally simpler.

Inverse-depth parameterization may be reconsidered if experimentation demonstrates significant initialization or convergence limitations.

### 7.5 Static landmark propagation

Initialized landmarks shall represent static environmental points.

Their nominal propagation model is:

    m_i(k+1) = m_i(k)

The navigation state shall be propagated using the selected kinematic model.

The covariance propagation should exploit the block structure associated with static landmarks rather than performing unnecessary generic dense-state operations.

**NAM-A2b.0 audit (not yet implemented):**

- **Ownership:** Generalize the existing `NavigationFilter` as the single owner of dynamic `x` and `P` (`D = 13 + 3N`). No second persistent navigation covariance. At `N = 0`, behavior shall match the validated 13-D navigation filter.
- **Prediction:** `P_RR^+ = F_R P_RR^- F_R^T + Q_R`, `P_RM^+ = F_R P_RM^-`, `P_MM^+ = P_MM^-` with `F_R`, `Q_R` evaluated at the **prior** navigation state (existing NAM rule). Do not form dense `F_aug` for routine prediction.
- **External navigation:** `H_aug = [H_R, 0]`; full-state Joseph correction; landmark rows of `K` may be nonzero through `P_RM`.
- **Landmark identity:** Stable logical landmark identifier separate from mutable state index; minimal estimator metadata only in the initial augmented slices.
- **Augmentation contract:** General grow of `P` via supplied mean, optional `P` cross-block to new landmark, and `3×3` landmark covariance; navigation-dependent init uses `J_x = [J_R, 0]` so inter-landmark cross-covariance at birth can propagate through `P_RM`.
- **Removal:** Retain subvector and submatrix via row/column shedding (selection `S P S^T`), not Schur marginalization.
- **Historical triangulation:** Lightweight pose buffers do **not** retain full cross-correlations with past states; triangulated initialization is an **approximation** unless explicit correlations are supplied—covariance inflation alone does not reconstruct missing terms.

Details and LocalSLAM reuse boundaries: [`docs/evidence/nam-a2b0/REPORT.md`](../evidence/nam-a2b0/REPORT.md).

**NAM-A2b.2 (implemented):** Augmented prediction uses `P_RR⁺ = F_R P_RR F_Rᵀ + Q_R`, `P_RM⁺ = F_R P_RM`, `P_MM⁺ = P_MM` with prior-state `F_R`, `Q_R`. External corrections use full gain `K = P Hᵀ S⁻¹` (via solve) and low-rank Joseph-equivalent covariance update on the complete `P`, then `normalize_quaternion_state_covariance` on the full state. Mapping-only visual gain masking remains deferred (A2b.5).

**NAM-A2b.4 (implemented):** Camera measurement mathematics. Frames: `W` world ENU, `A` actual payload AHRS FLU, `C` ROS optical (+X right, +Y down, +Z forward). Camera pose from estimated payload AHRS: `R_WC = R_WA R_AC`, `p_WC = p_WA + R_WA p_AC`. World→camera: `m_C = R_ACᵀ (R_WAᵀ (m_W − p_WA) − p_AC)`. Fixed intra-payload extrinsic from `slam-default.json` (same for `slam-rigid` and nonideal `slam-stabilized`). Core APIs: `camera_model`, `visual_measurements`, `visual_jacobians`.

**NAM-A3.1a.0 (audit):** LocalSLAM shared Vision implements Bouguet radial **`k1`,`k2` only**. Forward distort matches OpenCV for zero skew. Production `Projection_model` evaluates `Jac_Distort_a_point` at distorted pixels (do not inherit); `Jac_Distort_a_point` divides by `r` at the optical axis; undistort is fixed-iteration without status. Details: [`docs/evidence/nam-a3-1a0/REPORT.md`](../evidence/nam-a3-1a0/REPORT.md).

**NAM-A3.1a.1 (implemented):** Distortion-aware NAM camera mathematics in OpenCV-free `nam_core`. Supported: radial `k1`,`k2` (zero skew; `p1`,`p2`,`k3` must be exactly zero). Native-pixel domain: `z` and `h` are distorted when calibration is nonzero; no mandatory full-image rectification. Forward: `d=1+k1 r²+k2 r⁴`, axis-safe `J_d` at ideal `(x,y)`, `J_proj = J_K J_d J_π`. Inverse: axis-connected radial branch; safeguarded Newton+bisection; unnormalized bearing `[x,y,1]ᵀ`. Details: [`docs/evidence/nam-a3-1a1/REPORT.md`](../evidence/nam-a3-1a1/REPORT.md).

**NAM-A3.1b (implemented):** Visual foundation libraries and runtime ingestion. `nam_visual` (OpenCV, ROS-free): timestamped `CV_8UC1` frames, encoding conversion, bounded latest/previous store with clone-on-admit. `nam_ros`: CameraInfo→`CameraModelConfig` (explicit raw/rectified), reject unsupported coeffs/skew/ROI/binning/stereo Tx/non-identity R; operational full-image radial coverage; cached `RadialDomain` via `finalize_camera_model`; calibration lifecycle with generation identity; Image subscription preserving acquisition stamps; diagnostic mono8 topic for Plot2; **no** estimator clock/prediction/visual EKF from images. Extrinsics remain payload assembly `T_AC`. Details: [`docs/evidence/nam-a3-1b/REPORT.md`](../evidence/nam-a3-1b/REPORT.md).

**NAM-A3.2 (implemented):** Primary temporal association via pyramidal Lucas–Kanade in `nam_visual` (`track_optical_flow` → OpenCV `calcOpticalFlowPyrLK`). Configurable window/pyramid/iterations/ε/min-eigenvalue/border/FB; supplied `FeatureTrackId` preservation; frame-pair compatibility (stamp, generation, frame, size); forward–backward consistency with explicit rejection reasons; native distorted-pixel domain (no rectification inside the kernel). Fail-closed invalid CameraInfo clears retained frames. Quantitative navigation independence verified (exact state/covariance equality with visual ingest enabled). Test-only GFTT seeding for validation — **not** production detection/replenishment/TrackRegistry. Nav-assisted OF deferred to A3.4b. Details: [`docs/evidence/nam-a3-2/REPORT.md`](../evidence/nam-a3-2/REPORT.md).

**NAM-A3.3 (implemented):** Continuously operating candidate visual front end. Production GFTT detection behind composite eligibility mask `M_valid ∧ ¬M_mapped ∧ ¬M_candidate ∧ ¬M_target` (native CV_8UC1); soft population targets never override exclusions; grid spatial selection without SSC; persistent `TrackId` registry with bounded observation history (birth preserved); `VisualFrontend::process_frame` orchestration wired to NamNode when `Feature_frontend_enable`. Synthetic mapped/target exclusion fixtures only — actual mapped projection is A3.4b; descriptors/recovery A3.5; triangulation A4. Gate P: A3.2 distorted RMSE explained as diagnostic-fixture limitation; native distorted tracking validated with independent fiducials. Historical-mode nav independence exact with FE enabled. Details: [`docs/evidence/nam-a3-3/REPORT.md`](../evidence/nam-a3-3/REPORT.md).

**NAM-A3.4a (implemented):** Causal camera-time prior at acquisition epoch. Production default **temporary read-only** prediction (no authoritative clock/state mutation); committed prediction implemented for characterization / future A3.6. Chronological `CameraEvent` metadata queue merged with nav release (**nav before camera** at equal stamps); late events rejected; init-boundary statuses; calibration-generation association; `T_WC=T_WA T_AC` via existing geometry. Process-noise partition sensitivity quantified (`∑dt²`); no retune. Candidate FE unchanged. Details: [`docs/evidence/nam-a3-4a/REPORT.md`](../evidence/nam-a3-4a/REPORT.md).

**NAM-A3.4b (implemented):** Map-aware FE orchestration (prior before project/track/mask/detect); bounded `PendingFrameStore`; TrackId↔LandmarkId mapped lifecycle (loss ≠ EKF removal); authoritative `project_landmark` exclusions; optional nav-assisted PyrLK (default off) + bounded fallback; heuristic projection reliability (no P_zz yet); A3.5 recovery insertion point. Details: [`docs/evidence/nam-a3-4b/REPORT.md`](../evidence/nam-a3-4b/REPORT.md).

**NAM-A3.5 (implemented):** Camera-time projection uncertainty (`Σ_proj` / `S`) from coherent temporary `P_aug` blocks + validated visual Jacobians; selective ORB descriptors owned by `LandmarkId` in `nam_visual`; bounded projection-guided recovery (Hamming + ratio + Mahalanobis + 1:1); LostMapped→ActiveMapped before candidate replenishment; `M_recover ≠ M_detect`; target-mask protection; `Recovery_enable=false` default. Optical flow remains primary. No visual EKF / landmark init. Details: [`docs/evidence/nam-a3-5/REPORT.md`](../evidence/nam-a3-5/REPORT.md).

**Regular estimator cycle (NAM-A3.6a.1, implemented):** Nominal cycle frequency is governed by the fastest *configured* active correction frequency via explicit `Estimator_cycle_frequency_Hz` (shipped **50 Hz**; not raw AHRS rate; not numerical prediction count). Fixed acquisition-time lattice horizon `cycle_end = previous + T_nom` with window `(previous, current]`. `EstimatorCycleOrchestrator` selects ≤1 **latest-eligible** observation per logical modality (Attitude, HorizontalPosition, Altitude, PositionXYZ, Velocity; **VisualFrame**). Correction opportunity consumed on select (including gated attempts). Chronological predict-to-`t_acq` using existing `ensure_time` / process-noise kernels; different modalities may share one prediction at a common epoch; **tail predict** to cycle end; empty cycles still propagate. When a modality frequency equals the cycle frequency, that modality’s `MeasurementScheduler` is treated as unlimited inside the lifecycle processor view so ≤1/cycle alone enforces the rate (no double decimation). Temporary camera-time priors interleave in cycle order (nav before camera at equal stamp), remain nonmutating, and do not consume navigation modalities. Process noise remains `Q_d = G Q_n Gᵀ` with provisional `Sigma_accel=4.0` / `Sigma_alpha=0.25` retained after matched S0/S1 validation (Case E1). Details: [`docs/evidence/nam-a3-6a-1/REPORT.md`](../evidence/nam-a3-6a-1/REPORT.md).

**Authoritative VisualFrame correction (NAM-A3.6b, implemented; A3.8 production path superseded):** Equal-stamp order remains Nav → CameraPrior → VisualFrame. **Alt B** policy: associate on temporary camera-time prior; **conditional** authoritative predict-to-`t_c` only when eligible mapped observations exist; then **one joint** visual EKF correction (NAM-A3.8) with **no** intermediate predictions. Tracking-only FE may run on every released camera frame; ≤1 VisualFrame correction opportunity per cycle (latest eligible). New opt-in `Visual_correction_enable` (default **false**); `Visual_update_mode=0` remains MappingOnly (not “off”). Frame-level `VisualFrameObservations` dispatch enforces LandmarkId uniqueness, rejects candidates/predicted-only, and supports target-mask eligibility tagging. Late frames retain explicit rejection (no rollback / negative-time). Controlled fixture map refinement demonstrated under MappingOnly.

**A3 phase closure (NAM-A3.7, implemented):** Complete image-domain admission (`0 ≤ u ≤ W−1`, `0 ≤ v ≤ H−1`) at VisualFrame admit + EKF. Diagnostic one-shot `/nam/diagnostic_inject_map` (Trigger) seeds a controlled Cartesian map for validation only — **not** production landmark initialization. Image-driven OF → MappingOnly refinement verified offline; live MC/FW × rigid/stabilized missions produce nonzero `vis_corr` / `vis_lm` with MappingOnly navigation RMSE near the A3.6a.2 baseline. Primary association remains conventional LK; nav-assisted LK and descriptor recovery remain **optional, disabled by default**. Mapping-development profile: `nam_sim_params_a37_mapping.yaml`. Pending/camera admission deferred until estimator initialization to avoid unpaired overflow.

**Joint visual EKF (NAM-A3.8, implemented — supersedes sequential VisualFrame correction):** Production `apply_visual_frame_corrections` performs **one joint** correction per selected camera frame at a **common camera-time prior**. Accepted observations form stacked `z,h,r` with structured blocks `H_R,i` / `H_m,i`; `C_i = P(:,R) H_R,iᵀ + P(:,m_i) H_m,iᵀ`; full joint `S = H C + R` (block-diagonal `R`, dense off-diagonal innovation correlations); SPD solve `S Kᵀ = Cᵀ` (no explicit `S⁻¹`). **MappingOnly** (default): solve only map gain `K_M`; leave `x_R` and `P_RR` untouched; `P_RM ← P_RM − C_R K_Mᵀ`, `P_MM ← P_MM − K_M C_Mᵀ` (Joseph-equivalent with `K_nav=0`). **FullState** (optional): `P ← P − K Cᵀ` + one quaternion normalize. Single-observation API retained for diagnostics; sequential per-landmark Joseph is **not** the production VisualFrame path. Capacity **N=100** preserved; complete augmented `P` retained. Matched kernel benchmark vs LocalSLAM-style dense `H`/`inv(S)`/`P−=KHP` and vs prior sequential NAM: joint is ~9–17× faster than sequential and competitive with (typically faster than) the LocalSLAM-style dense batch under representative `N=100, M≤50` workloads. Details: [`docs/evidence/nam-a3-8/REPORT.md`](../evidence/nam-a3-8/REPORT.md).

**Mapped-landmark exclusion policy (architectural):** actively tracked → exclude around observation; lost but expected-visible → exclude around reliable prediction; out-of-view / invalid / removed → no exclusion; excessively uncertain projections must not mask arbitrarily large areas. Missing prior with nonempty map suspends new detection.

**Target exclusion (architectural):** external epoch-associated native masks; future uses include blocking new candidates and suppressing target-contaminated mapped observations without removing occluded landmarks.

**NAM-A2b.5 (implemented):** Configurable visual correction on the single-owner augmented estimator. Default **Mode 0 — MappingOnly**; optional **Mode 1 — FullState**. Both modes share complete `C = P Hᵀ`, `S = H P Hᵀ + R_uv`, and low-rank Joseph-equivalent `P⁺ = P − K Cᵀ − C Kᵀ + K S Kᵀ` with the **applied** gain. Mode 0 zeros navigation gain rows and preserves `x_R` / `P_RR` exactly (no quat normalize). Mode 1 uses conventional `K` and `normalize_quaternion_state_covariance`. External navigation corrections remain conventional in both modes. APIs: `visual_correction`, `NavigationFilter::update_landmark_observation`.

## 8. Measurement-update policy

### 8.1 Visual measurement model

For a landmark m_i observed at time k, the predicted image observation is:

    z_hat(i,k) = project(T_CW(k) * m_i)

**NAM-A2b.4 (implemented mathematics):** With navigation `x_R = [q_WA, ω_A, p_WA, v_WA]` and Cartesian `m_W`,

    d_W = m_W − p_WA
    y_A = R(q_WA)ᵀ d_W
    m_C = R_ACᵀ (y_A − p_AC)
    x = X_C/Z_C,  y = Y_C/Z_C,  r² = x²+y²
    xd = x (1 + k1 r² + k2 r⁴),  yd = y (1 + k1 r² + k2 r⁴)   # k1=k2=0 → pinhole
    h = [fx xd + cx, fy yd + cy]                                 # native pixels

Projection validity distinguishes geometrically valid inside/outside image, invalid depth, invalid input, and invalid camera model. Minimum depth default `0.1 m` (mathematical singularity guard; not a sensor range). Analytical blocks:

    H_m = J_π R_ACᵀ R_WAᵀ ∈ ℝ^(2×3)
    H_p = −H_m
    H_q = J_π R_ACᵀ J_rot
    H_R = [H_q, 0_(2×3), H_p, 0_(2×3)] ∈ ℝ^(2×13)

`J_rot = ∂[R(normalize(q))ᵀ d_W]/∂q` includes `quat_normalize_jacobian`. Angular- and linear-velocity blocks are exactly zero. Mounting mode is not an input: only actual payload AHRS pose, fixed `T_AC`, and calibration enter.

The visual innovation is the difference between the associated image observation and the predicted landmark projection.

The visual measurement Jacobian directly depends on the navigation state and the corresponding landmark state.

The implementation should exploit this sparse Jacobian structure while maintaining the full covariance.

### 8.2 Mapping-only baseline and optional full-state

The **shipped default** (`Visual_update_mode: 0`) is that visual innovations refine environmental landmarks without correcting the navigation mean or `P_RR`.

The navigation state remains driven by the kinematic propagation model and external navigation measurements under the default.

**Optional Mode 1** (`Visual_update_mode: 1`) applies a conventional full-state visual EKF correction for comparative experiments. ADR-ATP-001 establishes NAM as an independent navigation-aided mapper and does **not** prohibit an explicitly configured full-state visual option. Mapping-only remains the architectural default.

**NAM-A2b.5:** Both modes use the true observation Jacobian and complete innovation covariance. Mapping-only sets navigation rows of the **applied** gain to zero (does not zero `C` or drop `H_R` from `S`). Covariance uses the low-rank Joseph-equivalent form with that applied gain. Mode 0 restores `P_RR` exactly after the update; Mode 1 applies complete quaternion covariance normalization.

Conceptually (Mode 0):

    K_visual = [0; K_map]

Simply disabling navigation-state corrections while retaining a covariance update derived for an unconstrained optimal Kalman gain is not acceptable.

### 8.3 External navigation updates

External navigation measurements may also refine correlated landmark states through the augmented covariance.

This is a desirable candidate behavior, subject to verification of the mathematical formulation and consistency with the selected mapping-only policy.

### 8.4 Future visual navigation corrections

Allowing visual innovations to correct the navigation state would move NAM toward navigation-aided SLAM.

Such operation is not part of the initial mapping-only baseline.

It may be investigated later if justified, without changing the initial module responsibility established by ADR-ATP-001.

## 9. Hybrid visual front end

### 9.1 Design motivation

The existing LocalSLAM visual front end uses descriptor-based association and semi-active landmark search.

NAM does not initially require continuous descriptor-based association for every visible landmark.

A hybrid approach shall be investigated, combining:

- Efficient frame-to-frame optical-flow tracking.
- Selective prediction-aided recovery of previously initialized landmarks.

This provides a simpler primary association mechanism while preserving the ability to recover landmarks after occlusions and short-term revisits.

### 9.2 Primary temporal tracking

Sparse pyramidal Lucas–Kanade tracking shall be the initial baseline.

The visual front end should support:

- Shi–Tomasi, FAST or another suitable feature detector.
- Spatially distributed feature selection.
- Persistent temporal track identifiers.
- Pyramidal optical-flow tracking.
- Forward-backward consistency validation.
- Tracking-quality assessment.
- Feature replenishment.
- Geometric outlier rejection.

The specific detector, optical-flow parameters and outlier-rejection algorithms shall be selected through implementation and experimentation.

Alternative optical-flow approaches may be benchmarked later if necessary.

### 9.3 Navigation-aided tracking prediction

Predicted landmark projections may optionally initialize the optical-flow search.

This could improve tracking under larger image displacements.

However, conventional pyramidal optical flow should first be validated as the baseline.

Navigation-aided optical-flow initialization shall remain an optional enhancement.

### 9.4 Landmark identity versus track identity

A temporal visual track and a persistent environmental landmark shall have distinct identities and lifecycles.

A landmark may be associated with multiple successive temporal tracks.

Termination of a visual track shall not automatically imply removal of its associated landmark.

This distinction is fundamental to supporting:

- Temporary target-induced occlusion.
- Other temporary visual occlusions.
- Short-term departures from the field of view.
- Landmark recovery.
- Duplicate-landmark prevention.

### 9.5 Selective landmark recovery

Previously initialized landmarks may be recovered using their predicted image positions and stored appearance information.

Recovery should be attempted when:

- A previously masked landmark becomes unmasked.
- A recently out-of-view landmark returns to the camera field of view.
- An otherwise useful landmark loses its temporal track.
- New feature candidates may correspond to existing mapped landmarks.

The projected landmark uncertainty may be used to define a constrained recovery search region.

Candidate recovery methods include:

- ORB descriptor matching.
- Reference-patch matching.
- Reference-image optical flow.

ORB-based recovery is particularly interesting because suitable machinery may already exist within LocalSLAM.

The specific recovery algorithm remains open.

Recovery shall be selective rather than requiring exhaustive descriptor-based association on every frame.

Successful recovery shall establish a new temporal track associated with the existing landmark identity.

### 9.6 Duplicate prevention

New feature candidates should be checked against potentially corresponding existing landmarks before being initialized.

This is especially important when a target moves away from previously occluded terrain or when the drone revisits a recently mapped region.

## 10. Dynamic-region exclusion

### 10.1 Generic exclusion-mask interface

NAM shall optionally receive image exclusion masks.

The mapper shall remain independent of the semantic meaning of the excluded regions.

Masks shall be associated with the corresponding camera acquisition timestamps and image geometry.

The absence of a configured mask source shall permit normal standalone mapping.

The policy for missing or delayed masks when a mask source is expected shall be defined explicitly during implementation.

### 10.2 Mask-aware visual processing

Excluded image regions shall not contribute to:

- New feature detection.
- Candidate feature initialization.
- Visual observation association.
- Landmark refinement.
- Appearance-reference updates.

### 10.3 Optical-flow patch contamination

Optical-flow tracking operates on image neighborhoods rather than isolated feature centers.

A feature center outside the exclusion mask may still have a tracking patch partially overlapping a dynamic object.

The visual front end should therefore support configurable conservative mask expansion or equivalent patch-validity checks.

The implementation should consider the support region of the selected optical-flow and appearance-matching algorithms.

### 10.4 Temporary landmark occlusion

A mapped landmark entering an excluded region shall not automatically be removed.

Its estimated position, covariance and appearance information shall be retained subject to normal map-management constraints.

Masked observations shall not be used to refine the landmark.

Temporary masking shall not be interpreted as evidence of landmark failure.

## 11. Candidate feature pool

### 11.1 Purpose

Not every detected visual feature shall be immediately incorporated into the EKF state.

A lightweight candidate feature pool shall maintain visual tracks until they satisfy the landmark initialization requirements.

The candidate pool allows NAM to:

- Reject unreliable tracks before state augmentation.
- Accumulate sufficient triangulation geometry.
- Evaluate preliminary landmark consistency.
- Select spatially useful landmarks.
- Avoid unnecessary estimator-state growth.
- Maintain replacement candidates for map management.

### 11.2 Candidate information

A candidate may maintain:

- Temporal track identifier.
- Current image observation.
- Bounded observation history.
- References to historical camera poses.
- Tracking-quality information.
- Preliminary triangulation estimates.
- Optional convergence-filter state.
- Initialization status.

Candidate tracks shall remain outside the augmented EKF until admitted.

The candidate-pool capacity shall be independently configurable.

It may exceed the maximum number of initialized landmarks.

## 12. Lightweight historical camera-pose buffer

### 12.1 Initial design

A shared, bounded historical camera-pose buffer shall support delayed landmark initialization.

Historical camera poses shall remain outside the augmented EKF state.

The buffer may retain:

- Camera pose estimates.
- Acquisition timestamps.
- Marginal pose uncertainty, when useful.
- References required by candidate observations.

Candidate feature histories should reference shared historical poses rather than duplicate complete pose records.

### 12.2 Scope and limitations

The initial implementation shall not introduce:

- Stochastic pose cloning.
- Historical navigation-state augmentation.
- A sliding-window bundle-adjustment estimator.
- Full historical pose cross-covariance storage.

These approaches may improve statistical consistency but are considered unnecessary complexity for the initial initialization objective.

The historical buffer shall be bounded in size or duration.

Historical poses and candidate observations shall be removed according to an explicit lifecycle policy.

The handling of pose-history changes or navigation-frame corrections shall be addressed before supporting navigation sources that introduce discontinuous frame corrections.

## 13. Delayed landmark initialization

### 13.1 Primary initialization mechanism

Delayed visual triangulation shall be the primary initialization mechanism for the initial NAM implementation.

Unlike LocalSLAM, NAM does not require immediate landmark initialization to make the navigation state observable.

Consequently, the mapper can wait until a candidate has accumulated sufficient geometric information.

The objective is not to obtain a perfect landmark estimate before augmentation.

The objective is to obtain a sufficiently reliable initial Cartesian estimate, reject gross outliers and allow subsequent EKF observations to refine the landmark.

### 13.2 Minimum parallax

A configurable minimum parallax threshold shall provide the initial triangulation trigger.

Parallax shall be evaluated using viewing bearings expressed in a common reference frame, accounting for camera rotation.

For unit world-frame bearings b_1 and b_2:

    alpha = acos(b_1^T * b_2)

A candidate with insufficient parallax should continue accumulating observations rather than being classified as an outlier solely for lack of geometric observability.

A preliminary experimental range of approximately 2–5 degrees may be investigated.

No definitive threshold is established by this document.

### 13.3 Initial triangulation algorithm

The initial implementation should use a simple, computationally efficient triangulation method.

A suitable baseline is to triangulate using:

- The current candidate observation.
- A suitable historical observation selected according to parallax and tracking quality.

Additional historical observations may be used to validate the resulting estimate through reprojection.

This provides a lightweight multiview validation mechanism without requiring a nonlinear multiview optimizer.

Simple multiview triangulation may also be considered if its implementation and computational cost are reasonable.

### 13.4 Geometric validation

A candidate triangulation shall be validated before state augmentation.

Validation should consider:

- Minimum parallax.
- Positive depth in the relevant camera views.
- Finite and numerically valid coordinates.
- Reprojection consistency.
- Configurable admissible depth bounds.
- Tracking consistency.
- Exclusion-mask validity.
- Spatial usefulness and duplicate-landmark avoidance.

Invalid triangulations shall not contaminate candidate convergence filters.

The implementation should distinguish insufficient observability from evidence of an incorrect association or invalid geometric estimate.

## 14. Optional candidate convergence filters

### 14.1 Motivation

Repeated triangulation may provide additional evidence that a candidate landmark has reached a sufficiently stable preliminary estimate.

A lightweight bank of low-pass filters may be maintained outside the EKF state.

These filters are intended as initialization-quality indicators rather than statistically complete landmark estimators.

### 14.2 Preliminary position filtering

For a valid triangulated Cartesian estimate m_tri(k), a simple exponential filter may be used:

    m_filtered(k) =
        (1 - beta) * m_filtered(k-1)
        + beta * m_tri(k)

A filtered measure of the difference between successive valid estimates may also be maintained.

For example:

    e(k) = norm(m_tri(k) - m_filtered(k-1))

    e_filtered(k) =
        (1 - gamma) * e_filtered(k-1)
        + gamma * e(k)

The candidate may become eligible for initialization when its preliminary estimates exhibit sufficient consistency.

### 14.3 Reference-frame considerations

Filtering should preferably operate on Cartesian positions in a common reference frame.

Raw depth relative to the moving current camera should not be directly low-pass filtered across frames without accounting for the changing camera pose.

An alternative is to filter depth relative to a fixed reference camera pose.

### 14.4 Limitations

Temporal stability does not guarantee geometric correctness.

Repeated triangulations may share observations, navigation errors and systematic biases.

Consequently:

- Convergence filters shall not replace geometric validation.
- Estimate variation shall not be directly interpreted as a statistically consistent landmark covariance.
- Poor or invalid triangulations shall be rejected before filtering.

### 14.5 Experimental policies

The initial implementation should permit comparison of:

**Policy A:** Admit a candidate following its first geometrically valid triangulation.

**Policy B:** Admit a candidate only after multiple geometrically valid and mutually consistent triangulations.

The convergence mechanism should initially remain configurable.

Its adoption as a mandatory initialization requirement shall depend on experimental evidence.

## 15. Optional range information

### 15.1 General principle

Range information shall not be a mandatory dependency of the initial visual triangulation-based mapper.

NAM should support three progressively more sophisticated range-use configurations.

### 15.2 Mode 0 — Visual-only initialization

Landmarks are initialized through delayed visual triangulation.

Configurable absolute depth bounds provide basic geometric validation.

This shall be the initial implementation baseline.

### 15.3 Mode 1 — Range-aided depth validation

A valid range measurement may be used to establish a plausible depth interval for candidate landmarks.

Conceptually:

    d_min = eta_min * d_range

    d_max = eta_max * d_range

The factors shall be configurable.

The range-derived hypothesis must account for the geometric relationship between the rangefinder measurement and the candidate feature's viewing ray.

A raw rangefinder slant distance shall not automatically be interpreted as the depth of every image feature.

The admissible interval should accommodate:

- Terrain slope.
- Local height variation.
- Elevated static structures.
- Navigation uncertainty.
- Sensor calibration uncertainty.

Range-based depth validation is a proposed first extension to the visual-only baseline.

### 15.4 Mode 2 — Range-assisted initialization

The existing VSLAM-drone range-to-base methodology may be reused to provide an initial depth hypothesis and associated uncertainty.

Possible future uses include:

- Immediate Cartesian initialization.
- Initialization under insufficient visual parallax.
- Assistance during hovering or approximately pure rotational motion.
- Combining range hypotheses with multiview triangulation.

This functionality is deferred until the initial visual triangulation-based mapper has been validated.

### 15.5 Range measurement contamination

A rangefinder may measure a moving object rather than the static environment.

This is particularly relevant when a downward-facing camera tracks a target near the rangefinder beam.

When exclusion masks are available, the mapper should investigate projecting the range return or beam footprint into the corresponding image to identify potentially contaminated measurements.

Invalid or contaminated range measurements shall not be used as reliable static-environment depth information.

The mapper should fall back to visual-only initialization when suitable range information is unavailable.

## 16. Landmark covariance initialization

**Evidence-based refinement (NAM-A1):** camera projection validity and consistency between the nominal landmark initialization mean and the covariance-augmentation Jacobian are mandatory. The nominal point and `Gx` shall use the same camera origin and depth definition. Behind-camera and nonfinite projections shall yield explicit invalid results before computing image innovation covariance.

### 16.1 Initial approximation

The initial implementation shall use a lightweight, conservative landmark covariance approximation.

A candidate landmark may be represented as a depth hypothesis along its current viewing ray:

    m_i = p_C + R_WC * d_i * b(z_i)

where:

- p_C is the current camera position.
- R_WC is the camera orientation.
- d_i is the estimated distance along the viewing ray.
- b(z_i) is the unit bearing associated with the current pixel observation.

The triangulated Cartesian estimate and the selected initialization parameterization shall be geometrically consistent.

The initial covariance should consider:

- Current navigation-state uncertainty.
- Image measurement uncertainty.
- Conservative initial depth uncertainty.
- Optionally, triangulation geometry and preliminary estimate consistency.

The covariance should reflect the anisotropic nature of monocular landmark initialization, particularly the greater uncertainty typically associated with depth.

### 16.2 Covariance augmentation

For an initialization function:

    m_new = g(x, q)

the first-order augmentation may use:

    G_x = derivative of g with respect to x
    G_q = derivative of g with respect to q

Under the approximation that initialization measurement errors are independent of prior state errors:

    P_xm = P * G_x^T

    P_mm = G_x * P * G_x^T
           + G_q * R_q * G_q^T

The new landmark shall be augmented together with its corresponding cross-covariance blocks.

This preserves correlations inherited from the current navigation state and its correlations with existing landmarks.

### 16.3 Historical uncertainty approximation

Delayed triangulation uses uncertain historical navigation poses.

The initial lightweight implementation will not preserve all correlations between historical poses, triangulated depth, current observations and the existing augmented state.

This is an explicitly accepted approximation for the initial design.

Conservative uncertainty assignment or inflation may be investigated to mitigate overconfidence.

Subsequent visual refinement is expected to improve landmark estimates, but does not by itself guarantee recovery of missing statistical correlations.

The practical consequences of this approximation shall be evaluated experimentally.

### 16.4 Measurement reuse

Observations used to initialize a landmark shall not subsequently be treated as new independent EKF measurements.

This includes the current image observation if it contributed to the initialization.

### 16.5 Future improvements

Possible future improvements include:

- Analytical triangulation uncertainty propagation.
- Monte Carlo stochastic triangulation.
- More complete historical relative-pose uncertainty modeling.
- Shared range-noise covariance treatment.
- Stochastic pose cloning, if justified.

These are not prerequisites for the initial implementation.

## 17. Landmark observation lifecycle

Initialized landmarks shall maintain observation status independently of their geometric state.

The initial logical observation states are:

| State | Meaning |
|---|---|
| Actively tracked | Associated with a valid current temporal visual track. |
| Masked | Temporarily excluded by an image mask. |
| Outside field of view | Not currently observable within the camera image. |
| Recovery candidate | Potentially visible and eligible for appearance-based recovery. |
| Expected visible but unmatched | Predicted to be observable but not successfully associated. |

These states shall support landmark recovery and map management.

They shall not automatically imply landmark deletion.

Repeated failures to associate an expected visible landmark may provide evidence of poor landmark quality, subject to suitable visibility and uncertainty checks.

## 18. Bounded local map management

### 18.1 General policy

NAM shall maintain a bounded local map.

The initial implementation does not require persistent global mapping or long-term loop closure.

The map should retain useful environmental geometry while maintaining sufficient capacity for newly observed regions.

### 18.2 Temporary landmark retention

Landmarks shall be retained for a configurable period after:

- Temporary masking.
- Loss of temporal tracking.
- Departure from the camera field of view.

This enables recovery during target-induced occlusion and short-term revisits.

### 18.3 Capacity management

When the landmark budget is reached, the mapper shall select which landmarks to retain or replace.

Potential selection criteria include:

- Landmark uncertainty.
- Spatial distribution.
- Observation history.
- Recent visibility.
- Distance from the current camera footprint.
- Recovery potential.
- Repeated association failures.
- Geometric usefulness.

Temporary masking shall not by itself constitute a negative quality indicator.

### 18.4 Spatial coverage

The mapper should favor spatially distributed landmarks rather than unnecessarily dense clusters.

This is particularly useful for downstream local terrain estimation.

Map-management decisions shall remain target-agnostic.

### 18.5 Active and inactive landmark balance

The initial design shall avoid rigidly partitioning the landmark budget into fixed active and inactive quotas.

Instead, configurable retention and replacement policies should permit the map to adapt to flight behavior.

### 18.6 Landmark removal

Removal of a landmark from the covariance-form EKF shall correctly preserve the marginal state and covariance of the retained variables.

An evicted landmark shall not be reintroduced as a statistically independent copy of its previous estimate without an appropriate initialization policy.

The initial design does not require an additional persistent archive of evicted landmarks.

## 19. Landmark quality and map publication

The mapper shall distinguish between:

1. Candidate visual tracks.
2. Initialized landmarks.
3. Landmarks with sufficient quality for downstream geometric use.

A newly initialized landmark represents a preliminary spatial hypothesis.

Its quality may be assessed using:

- Estimated uncertainty.
- Number and history of valid observations.
- Reprojection consistency.
- Viewing geometry.
- Initialization method.
- Successful refinement.

Map publication should provide sufficient information for downstream modules to distinguish mature landmarks from poorly constrained hypotheses.

The exact publication policy and quality thresholds remain open.

Masked or temporarily out-of-view landmarks may remain useful for terrain inference if their spatial estimates remain sufficiently reliable.

## 20. Computational efficiency

The initial optimization strategy shall preserve the full covariance representation while exploiting estimator and front-end structure.

### 20.1 Structured propagation

Only the navigation state has a nontrivial dynamic propagation model.

Static landmark covariance blocks need not undergo unnecessary generic dense-state propagation.

### 20.2 Sparse visual measurement structure

Each visual observation directly depends on the navigation state and one landmark.

The implementation should exploit this structure when computing innovations, innovation covariances and Kalman gains.

Sequential and batched update strategies may be compared.

The covariance update remains generally dense.

### 20.3 Bounded resources

The implementation shall maintain configurable bounds for:

- Initialized landmarks.
- Candidate visual tracks.
- Historical camera poses.
- Candidate observation histories.
- Landmark recovery attempts.
- Landmark initializations per processing interval.

These bounds should prevent uncontrolled computational and memory growth.

### 20.4 Independent processing frequencies

The architecture should permit visual tracking, estimator updates, landmark recovery and map publication to operate at different frequencies.

Optical flow may operate on every processed image while landmark refinement occurs at a configurable lower frequency.

Observation selection and reduced visual-update frequency shall be treated as optional performance optimizations.

### 20.5 Optimization priorities

Optimization should initially focus on:

- Avoiding unnecessary descriptor computation.
- Selective landmark recovery.
- Structured covariance propagation.
- Sparse measurement computations.
- Bounded map size.
- Efficient memory management.
- Avoiding unnecessary triangulation attempts.

More sophisticated covariance approximations shall be considered only if profiling demonstrates a need.

## 21. Conceptual external interfaces

### 21.1 Inputs

- Timestamped camera images.
- Camera calibration.
- Sensor extrinsic calibration.
- External navigation measurements or poses.
- Optional range measurements.
- Optional image exclusion masks.
- Module configuration and lifecycle commands.

### 21.2 Outputs

- Metric Cartesian environmental landmarks.
- Landmark identities.
- Landmark uncertainty.
- Landmark quality and observation status.
- Map reference frame.
- Map timestamps and validity information.
- Estimator and visual-processing diagnostics.

The internal navigation estimate may also be exposed for diagnostics and evaluation.

NAM shall not become the authoritative flight-control navigation source as part of the initial mapping-only design.

The internal full covariance shall be maintained regardless of the initial publication format.

Whether downstream modules require individual covariance blocks, selected cross-correlations or another representation of correlated map uncertainty remains an interface-design decision.

## 22. Timing and reference frames

All visual observations shall retain their original acquisition timestamps.

Camera poses used for tracking prediction, triangulation and visual updates shall correspond to the relevant observation times.

Exclusion masks shall be temporally and geometrically associated with their corresponding images.

The implementation shall define explicit policies for:

- Delayed measurements.
- Missing navigation information.
- Missing or delayed masks.
- Stale range measurements.
- Historical pose-buffer management.
- Navigation-frame initialization and discontinuities.

Coordinate-frame and calibration conventions should reuse existing VSLAM-drone conventions where appropriate.

**NAM-A2b.4:** Camera optical frame is ROS optical; navigation pose for projection is the **actual payload AHRS** `T_WA`; fixed `T_AC` from the slam-default assembly. Undistorted pinhole matches the unified-payload CameraInfo domain.

## 23. Validation strategy

### 23.1 General principles

NAM shall be validated incrementally and independently of VDT and STE.

Synthetic measurements, Webots simulation and recorded sensor data may be used.

Initial experiments should isolate individual sources of error before introducing realistic combined conditions.

### 23.2 Navigation conditions

Validation should progressively consider:

- Perfect navigation poses.
- Noisy navigation measurements.
- Constant navigation biases.
- Temporally correlated navigation errors.
- Different navigation measurement frequencies.
- Representative aerial motion.

### 23.3 Initialization validation

Candidate initialization experiments should evaluate:

- Minimum parallax requirements.
- Triangulation accuracy.
- Reprojection consistency.
- Outlier rejection.
- Initialization latency.
- Candidate admission rate.
- Initial covariance calibration.
- Subsequent landmark refinement.
- Optional low-pass convergence policies.
- Optional range-based depth validation.

### 23.4 Occlusion and recovery validation

Experiments should include:

- Moving exclusion masks.
- Temporary feature occlusion.
- Reappearance of previously mapped features.
- Short-term departures from the field of view.
- Rapid revisits to recently mapped terrain.
- Incorrect or ambiguous recovery candidates.

Relevant metrics include recovery success, incorrect association rate, duplicate-landmark rate and preservation of landmark identity.

### 23.5 Mapping accuracy

Evaluation should distinguish:

- Absolute landmark position accuracy.
- Relative environmental geometry.
- Landmark depth and vertical accuracy.
- Spatial coverage.
- Map stability.
- Landmark uncertainty consistency.

For the intended downstream application, additional diagnostic metrics may include:

- Local plane-normal error.
- Surface-height error.
- Plane-fitting residuals.
- Geometric support around excluded regions.

A constant navigation-frame translation bias may preserve local geometric structure while degrading absolute map accuracy.

Both effects should be evaluated independently.

### 23.6 Runtime evaluation

Performance evaluation should include:

- Visual tracking processing time.
- Landmark recovery processing time.
- Initialization processing time.
- Navigation propagation time.
- EKF visual-update time.
- Memory consumption.
- Landmark capacity.
- Candidate-pool size.
- Sustained processing frequency.
- Worst-case or high-percentile processing latency.

The initial landmark budget and update frequencies shall be refined using measured performance rather than theoretical complexity alone.

## 24. Preliminary implementation roadmap

The following development sequence reflects the NAM-A1 audit and NAM-A1b package scaffolding.

### NAM-A1 — Focused source-code audit

Investigate reusable VSLAM-drone machinery, existing mathematical formulations, software dependencies and opportunities for selective extraction.

Completed: [NAM-A1 report](../evidence/nam-a1/REPORT.md). No broad refactoring was performed.

### NAM-A1b — Independent package scaffolding

Establish `src/nam` with ROS-independent `nam_core`, coding conventions and this design document at version 0.2.

Completed: package and scaffold smoke test only; no estimator functionality.

### NAM-A2a.1 — Direct-state quaternion foundation

Establish the 13-D navigation-state layout, quaternion/rotation conventions, quaternion utilities, normalization Jacobian and covariance transformation inside `nam_core`, with independent finite-difference verification.

Completed.

### NAM-A2a.2 — Nominal free-motion transition

Closed-form deterministic `x⁺ = f(x⁻, dt)` with world-frame velocity, isotropic damping defaults of zero, prior-state evaluation and explicit quaternion normalization.

Completed: nonlinear transition only; no analytical `F`, process noise or measurements.

### NAM-A2a.3 — Analytical discrete transition Jacobian

Independently derive and FD-verify `F = ∂f/∂x⁻` against the **actual implemented** transition (including normalization), evaluated at the prior state.

Completed: analytical `F` with multiply / Exp_q / normalize chain rule; prior-state regression; substep composition. No process noise.

### NAM-A2a.4a — Six-input acceleration process noise

Acceleration-driven transition, `b(λ,dt)`, analytical `G` (13×6), `Q_n`, induced `Q_d`.

Completed: stochastic mathematical foundation; no integrated `P` prediction.

### NAM-A2a.4b — Integrated covariance prediction

Integrate `x⁺ = f_nominal(x⁻, dt)` and `P⁺ = F P⁻ Fᵀ + G Q_n Gᵀ` using verified components.

Completed: `NavigationFilter` with atomic init/predict and prior-state evaluation.

### NAM-A2a.5a — Common EKF correction and position updates

Joseph correction, quaternion covariance normalization after additive updates, world-frame XY/XYZ position measurements, optional NIS gating.

Completed.

### NAM-A2a.5b — Altitude and world-frame velocity measurement updates

External altitude and linear-velocity measurement models using the common correction machinery.

Completed.

### NAM-A2a.5c — Attitude measurement updates

Quaternion / orientation residual formulation and covariance semantics.

Completed.

### NAM-A2a.6a — Navigation initialization from external measurements

Direct initialization from attitude and complete position; optional velocity; unobserved-rate covariances; world-frame preservation.

Completed.

### NAM-A2a.6b0 — Configuration conventions and NAM configuration foundation

Operational parameter inventory, `nam_params.yaml`, typed `NamConfig`, validation, 50 Hz attitude scheduling config.

Completed.

### NAM-A2a.6b1 — Estimator clock, chronological processing and attitude scheduling

`NavigationProcessor`, integer-ns timestamps, measurement-driven prediction, phase-preserving 50 Hz attitude selection, config-driven R/gating/velocity aiding, temporal diagnostics.

Completed.

### NAM-A2a.6b1b — Generic per-modality measurement scheduling

Shared `MeasurementScheduler`; independent modality state; zero-as-unlimited; execution-speed independence; default behavior preserved.

Completed.

### NAM-A2a.6b2a — Bounded asynchronous measurement buffering and chronological dispatch

`NavigationMeasurementBuffer`: identity, bounded reorder/watermark, overflow reject-new, flush/advance, diagnostics; chronological release into `NavigationProcessor`. Frequency selection remains in the processor. Completed.

### NAM-A2a.6b2b.0 — LocalSLAM Mode 1 historical initialization audit (complete)

Read-only audit of Mode 1 / C1 historical attitude and LS-INIT-A6 external-XY velocity initialization. See [`docs/evidence/nam-a2a6b2b0/REPORT.md`](../evidence/nam-a2a6b2b0/REPORT.md).

### NAM-A2a.6b2b.1a — Historical quaternion attitude mathematical kernel (complete)

`quat_log_map`, WLS utility, `estimate_historical_attitude`. Instantaneous A2a.6a unchanged.

### NAM-A2a.6b2b.1b — Historical position and linear-velocity initialization (complete)

Uniform-weight CV regression at explicit \(t_0\); XYZ and independent XY+altitude paths; shared readiness config; no silent component fabrication; independent of direct velocity aiding. Instantaneous A2a.6a and attitude kernel unchanged.

### NAM-A2a.6b2b.2 — Bounded historical measurement collection and temporal readiness (complete)

`HistoricalNavigationCollector`: native-rate attitude + independent position streams; time/capacity pruning; explicit readiness at caller-supplied epoch via existing kernels; buffer integration; checked split assembly.

### NAM-A2a.6b2b.3 — Integrated historical initialization lifecycle, initial covariance assignment and estimator activation (complete)

Historical state/covariance assembly (Gate A) + `NavigationLifecycle` (Gate B): modes 0/1, position path, activation pending, finalized epoch, \(t>t_0\) boundary, scheduler anchor. Next: **6c** ROS adapter / config loading / activation interface.

### NAM-A2a.6c — ROS 2 navigation sensor adapter, activation interface and configuration loading (complete)

`nam_ros` library + `nam_node`: parameter loading with validation and runtime immutability, message conversions (stamps, frames, attitude/position/altitude/velocity), odometry output with propagated covariance, enable service and lifecycle-state topic, launch file. No Webots / flight validation (6d).

### NAM-A2a.6d.0 — Webots navigation integration audit (complete)

Read-only audit of standalone Webots + LocalSLAM simulation contracts for NAM. Verified: live `/payload/*` publishes AHRS (`/payload/imu`) and `/clock` but **no** external XY or altitude; packaged altitude `.relative` is spawn-relative (\(z-z_0\)); legacy webotbridge altitude is noisy absolute GPS \(z\). NAM frame checks require `Body_frame_id`/`World_frame_id` overrides (or aiding published as `odom` + `payload_ahrs`). LocalSLAM Mode 1 cannot provide continuous external XY (Mode 2–gated); nav-only LS comparison optional/non-blocking. Process-noise LS σ values are approximate engineering references only (different discrete model / frames). Details: `docs/evidence/nam-a2a6d0/REPORT.md`. No production behavior claimed from this audit.

### NAM-A2a.6d.0b — Existing simulated navigation sensor reuse (complete)

Legacy XY/altitude are Webots Mavic GPS + `webotbridge` IID Gaussian σ (not a deep separate sensor library). Unified stack omits GPS read/publish by contract. Direct webotbridge reuse with `mission_runner` is incompatible. Recommended 6d.1 path: opt-in GPS acquisition + same σ model inside unified sensor/payload ROS (default off); demote parallel truth-only NAM bridge. Details: `docs/evidence/nam-a2a6d0b/REPORT.md`.

### NAM-A2a.6d.1 — Unified navigation sensor integration and multi-vehicle smoke (complete)

Opt-in common navigation measurement in the unified payload stack (`NavigationErrors` + optional `sensors.navigation`): absolute ENU reference at `payload_ahrs` (or `aircraft_body`), configurable 32 ms lattice period, seeded IID Gaussian σ_xy / σ_z independent of IMU errors, default off. Shared ROS topics `/payload/external_position_xy` and `/payload/navigation_altitude` (`PointStamped`) for both Mavic and kinematic fixed wing. NAM consumes them via existing `nam_node` + provisional `nam_sim_params.yaml` (historical Mode 1, XY+altitude path, velocity aiding off, frames `odom` / `payload_ahrs`). Thin harness `docs/evidence/nam-a2a6d1/run_smoke.sh` reuses `mission_runner --ros-payload`. Smoke MC-A/B and FW-A/B (noise-free and σ=0.5/0.05) initialized and continued ordinary navigation. No webotbridge co-start; no LS/GS/dynamics edits. Details: `docs/evidence/nam-a2a6d1/REPORT.md`.

### NAM-A2a.6d.2 — Representative multi-vehicle navigation validation (complete)

Four baseline experiments (MC/FW × `slam-rigid`/`slam-stabilized`) on the earth-rectangle mission with common noisy nav aiding and Mode-1 historical init. Exact-ns / SLERP truth association; nonideal gimbal characterized (payload roll ≪ aircraft roll on stabilized). FW banked-turn lag under provisional `Sigma_accel=1.5` documented; controlled `Sigma_accel=3.0` ablation improves turn tracking but is not shipped. Camera-enabled coexistence verified. Mode 0 preserved, unused in flight matrix. Details: `docs/evidence/nam-a2a6d2/REPORT.md`. **GO for A2b.**

### NAM-A2a.6d.3 — Optional LocalSLAM nav-only reference comparison

Deferred / optional. Proceed to A2b: bounded augmented Cartesian landmark core.

### NAM-A2b.0 — Augmented estimator architecture and LocalSLAM reuse audit (complete)

Read-only audit: state ownership, structured prediction, external vs mapping-only correction policies, augmentation/removal contracts, camera/extrinsic assessment, reuse matrix, verification plan, implementation roadmap. **No production estimator changes.** Report: [`docs/evidence/nam-a2b0/REPORT.md`](../evidence/nam-a2b0/REPORT.md). **GO for A2b.1.**

### NAM-A2b.1 — Augmented state representation and covariance ownership (complete)

Implemented in `NavigationFilter`: authoritative `x_` (`13 + 3N`), `P_` (`D×D`), `LandmarkSlot` stable IDs, navigation accessors (13-D by value), augmented accessors, test-only synthetic assignment, unsupported predict/correct when `N > 0`. Report: [`docs/evidence/nam-a2b1/REPORT.md`](../evidence/nam-a2b1/REPORT.md). **GO for A2b.2.**

### NAM-A2b.2 — Structured augmented prediction and external navigation correction (complete)

Block-structured `P⁺` via `predict_augmented_covariance`; external measurements use `H = [H_R, 0]` with `apply_nav_prefix_measurement_correction` (low-rank Joseph-equiv. `P - K Cᵀ - C Kᵀ + K S Kᵀ`); indirect landmark refinement enabled. Dense-reference verification through **N = 100**. [`docs/evidence/nam-a2b2/REPORT.md`](../evidence/nam-a2b2/REPORT.md). **GO for A2b.3.**

### NAM-A2b.3 — Cartesian landmark augmentation and removal (complete)

`NavigationFilter::augment_landmark` / `augment_landmark_from_navigation` / `remove_landmark` / `remove_landmarks`; general `P_aug = [P,C;Cᵀ,P_new]`; navigation-dependent `C = P(:,nav) J_Rᵀ`, `P_new = J_R P_RR J_Rᵀ + R_conditional`; `Max_landmarks` via `NamConfig` → ROS → filter; full augmented-covariance PSD check at augmentation boundary; exact principal-submatrix removal. [`docs/evidence/nam-a2b3/REPORT.md`](../evidence/nam-a2b3/REPORT.md). **GO for A2b.4.**

### NAM-A2b.4 — Camera projection and visual measurement Jacobians (complete)

`CameraModelConfig` / `project_landmark` / `compute_landmark_projection_jacobians`; default slam-payload calibration + extrinsic; MC/FW × rigid/nonideal-stabilized mathematical fixtures; independent FD of `J_π`, `J_rot`, `H_q`, `H_p`, `H_m`, `H_R`, augmented `H`; dense Joseph attitude predecessor closure. [`docs/evidence/nam-a2b4/REPORT.md`](../evidence/nam-a2b4/REPORT.md). **GO for A2b.5.**

### NAM-A2b.5 — Configurable visual measurement correction (complete)

`VisualUpdateMode` MappingOnly (default) / FullState; structured `C`/`S`; constrained vs full gain; low-rank Joseph; Mode-0 exact `x_R`/`P_RR` preservation; Mode-1 quat normalize; `update_landmark_observation`; `Visual_update_mode` / `Sigma_cam_uv` / visual NIS gating via NamConfig→ROS→filter. [`docs/evidence/nam-a2b5/REPORT.md`](../evidence/nam-a2b5/REPORT.md). **GO for A2b.6.**

### NAM-A2b.6 — Integrated synthetic navigation-aided mapping validation (complete)

Deterministic synthetic harness under `src/nam/test/synthetic/`: ground-truth trajectories (T1 straight, T2 rounded rectangle, T3 circular); four MC/FW × rigid/nonideal-stabilized mounting fixtures; independent pinhole observation reference; external attitude (right-composed `Exp_q`), XY/altitude, and optional velocity noise; matched prediction schedule across compared configurations A0/A/B/C; independent and navigation-dependent landmark initialization; scenarios S0–S4 (known-answer, nominal noisy, degraded XY aiding, XY outage, dynamic landmark lifecycle). **Mapping-only navigation independence** verified (exact `x_R` / `P_RR` agreement vs A0/A across matched partitions). Representative **N=100** augmented operation and reproducibility regression in `test_nam_synthetic_*`. Machine-readable campaign summary: [`docs/evidence/nam-a2b6/artifacts/campaign_summary.csv`](../evidence/nam-a2b6/artifacts/campaign_summary.csv). [`docs/evidence/nam-a2b6/REPORT.md`](../evidence/nam-a2b6/REPORT.md).

**NAM-A2b.6a (investigation):** Large E3/E4 A0 horizontal errors are **confirmed** as expected zero-mean acceleration model mismatch under sustained centripetal acceleration (\|a_c\|=9 m/s²) with diagnostic `Sigma_accel=0.35` too small relative to the maneuver (overconfident P, tiny XY gains, persistent innovations). Exact XY / exact init do not remove the anomaly; matched-speed straight flight and larger harness-local `Sigma_accel` do. Plot2 replay + static trajectory artifacts: [`docs/evidence/nam-a2b6a/REPORT.md`](../evidence/nam-a2b6a/REPORT.md). Shipped defaults unchanged in 6a.

### NAM-A2b.6b — Navigation process-noise tuning and operational configuration (complete)

Bounded tuning campaign (no EKF redesign): `Sigma_accel` / `Sigma_alpha` sweeps, combined refinement, damping ablation (retain λ=0), multi-seed + held-out robustness, prediction-schedule sensitivity (P1/P2 synthetic; P3 Webots), sensor-uncertainty check. **Selected common provisional operational configuration:** `Sigma_accel=4.0` m/s², `Sigma_alpha=0.25` rad/s², zero damping — promoted to shipped `nam_params.yaml`, `NamConfig::ShippedDefaults()`, and `nam_sim_params.yaml`. Webots validation: MC/FW × `slam-rigid` / nonideal `slam-stabilized` on earth-rectangle with Mode-1 historical init; FW XY RMSE ~1.17→0.49 m vs prior sim overlay; MC slight noise trade-off. Mapping regression: FW Mode-B map RMSE ~11→0.85 m; Mode-0 navigation independence preserved. Artifacts: [`docs/evidence/nam-a2b6b/REPORT.md`](../evidence/nam-a2b6b/REPORT.md). **GO for NAM-A3.0** (simulation-validated provisional nav config; not real-flight tuning).

### Mathematical verification policy

- Independently verify every analytical Jacobian against central finite differences of the **actual implemented** nonlinear function.
- Reused derivatives face the same requirement.
- Document quaternion perturbation conventions (additive components) and whether normalization is included in the differentiated map.
- Document finite-difference step sizes and absolute/relative tolerances; report maximum discrepancies.
- For future discrete prediction `x⁺ = f(x⁻, dt)`, evaluate `F = ∂f/∂x⁻` at the **prior** state with the same `dt`; do not substitute the predicted state as the Jacobian evaluation point.
- If a transition includes quaternion normalization, `F` must match that discrete map (tangent-space projector at `dt → 0` for a unit quaternion), not an unconstrained identity.

### NAM-A3.0 — Hybrid optical-flow front-end architecture audit (complete)

Focused LocalSLAM/shared-component reuse audit without production front-end implementation. LocalSLAM’s visual path is ORB+SSC+FLANN descriptor matching (**no** production PyrLK). NAM retains an **optical-flow-first** hybrid: pyramidal LK primary association; selective ORB-style recovery for lost mapped landmarks; persistent `TrackId` distinct from EKF `LandmarkId`; authoritative map/nav remain in `NavigationFilter`. Reuse: SSC (license diligence), image/CameraInfo patterns, Plot2 image pane, NAM camera/visual APIs; **independent** LK/FB/track registry. Navigation-assisted LK is optional/experimental. Camera-time integration must use acquisition stamps and regress prediction-partition (Σdt²) under provisional `Sigma_accel=4`. OpenCV stays out of `nam_core`. Roadmap A3.1–A3.7; triangulation remains A4. Details: [`docs/evidence/nam-a3-0/REPORT.md`](../evidence/nam-a3-0/REPORT.md). **GO for NAM-A3.1.**

### NAM-A3.1a — Distortion-aware camera mathematics

- **A3.1a.0 (complete):** LS Vision distortion/Jacobian audit + isolated numerical verification.  
- **A3.1a.1 (complete):** Distortion-aware NAM projection, analytical Jacobians, inverse/bearing APIs; zero-D regression; synthetic distorted mapping. Report: [`docs/evidence/nam-a3-1a1/REPORT.md`](../evidence/nam-a3-1a1/REPORT.md).

### NAM-A3.1b — Visual library, CameraInfo, image ingestion, Plot2 (complete)

`nam_visual` + runtime CameraInfo/image admission + diagnostic Plot2 path; navigation independence; live MC/FW×mount validation. Report: [`docs/evidence/nam-a3-1b/REPORT.md`](../evidence/nam-a3-1b/REPORT.md). **GO for NAM-A3.2.**

### NAM-A3.2 — Primary PyrLK optical-flow tracking kernel (complete)

Production `nam_visual` PyrLK + FB validation + OF config + deterministic/sequence characterization; fail-closed invalid calibration; quantitative nav independence. Report: [`docs/evidence/nam-a3-2/REPORT.md`](../evidence/nam-a3-2/REPORT.md). **GO for NAM-A3.3.**

### NAM-A3.3 — Mask-aware detection, replenishment, candidate registry (complete)

Production GFTT + composite masks + TrackId registry + VisualFrontend; hist-mode nav independence; MC/FW×mount continuous validation. SSC not incorporated. Report: [`docs/evidence/nam-a3-3/REPORT.md`](../evidence/nam-a3-3/REPORT.md). **GO for NAM-A3.4a.**

### NAM-A3.4a — Camera-time prior foundation (complete)

Temporary-prior production interface + chronological camera events + partition characterization. Report: [`docs/evidence/nam-a3-4a/REPORT.md`](../evidence/nam-a3-4a/REPORT.md).

### NAM-A3.4b — Map-aware association (complete)

Mapped tracks, projections, exclusions, optional assisted OF. Report: [`docs/evidence/nam-a3-4b/REPORT.md`](../evidence/nam-a3-4b/REPORT.md). **GO for NAM-A3.5.**

### NAM-A3.5 — Selective descriptor recovery (complete)

Camera-time `P_zz` / recovery lifecycle. Report: [`docs/evidence/nam-a3-5/REPORT.md`](../evidence/nam-a3-5/REPORT.md). **GO for NAM-A3.6a** (process-noise partition investigation).

### NAM-A3.6+ — Process noise and visual correction

Prediction-partition-consistent process noise (A3.6a); camera-time commit + visual observation dispatch (A3.6b); integrated validation (A3.7); triangulation (A4).

Temporary priors support association; A3.6 must commit before visual EKF correction.

### NAM-A4 — Delayed triangulation and Cartesian augmentation (implemented)

Lightweight `CameraPoseHistory` (causal camera-time prior snapshots), multi-view linear delayed triangulation, depth-ray nav-dependent init covariance with parallax-inflated `R_cond`, grouped augmentation (construction PSD), candidate promotion, and production ordering after joint VisualFrame correction (including empty-observation frames so an empty map can bootstrap). Live empty-map MC/FW missions fill to `Max_landmarks=100` without diagnostic inject. Range-assisted init remains deferred. Details: [`docs/evidence/nam-a4/REPORT.md`](../evidence/nam-a4/REPORT.md). **GO for NAM-A5.**

### NAM-A5 — Motion-aware local map management (implemented)

Bounded continuously evolving local mapper: soft motion-aware detection/init priority (hard exclusion masks preserved), `LandmarkManagementTable` with visibility/track/correction quality, lexicographic removal, capacity-driven grouped replacement (remove then augment), and sustained empty-map MC/FW×mount validation after saturation. Configurable `Max_landmarks` (not hardcoded). Descriptor recovery remains limited until reference descriptors are created at birth. Details: [`docs/evidence/nam-a5/REPORT.md`](../evidence/nam-a5/REPORT.md). **GO — continuous local mapping accepted.**

### NAM-QA baseline — Progressive init and correspondence validation (accepted)

Authoritative production initialization baseline (NAM-QA-A1 → A2a R1), consolidated in `nam_params.yaml` / `NamConfig` defaults:

- Progressive delayed triangulation with temporal low-pass on anchor-relative depth and parallax.
- Tilt-rate promotion gate `Landmark_init_max_tilt_rate_radps=0.03` (velocity gate available, disabled at 0).
- Destination-patch corner-ratio validation `OF_min_corner_ratio=0.08`.
- Navigation-derived epipolar validation `Landmark_init_max_epipolar_sin=0.035` (skip when baseline &lt; 0.05 m).
- Unreliable triangulation samples rejected **before** progressive filters.
- Pair-depth consistency and essential-matrix RANSAC **not** enabled.

Validation scope: Mavic quadcopter, rigid payload, native camera, short L-turn, ~44.5 m AGL. Not independently validated for fixed-wing or stabilized mounts. Known limitations: permissive `Landmark_init_max_rel_depth_uncertainty=5.0`; residual moderate init outliers; matched production FE timing still outstanding; mapped reassociation / visual-correction QA pending. Init-only experiments use `nam_sim_params_qa_init_only.yaml` (corrections off) without the historical overlay chain. Details: [`docs/evidence/nam-qa-baseline/REPORT.md`](../evidence/nam-qa-baseline/REPORT.md), [`docs/evidence/nam-qa-a2a/REPORT.md`](../evidence/nam-qa-a2a/REPORT.md).

### NAM-A6 — Mask-aware mapping and selective recovery

Strengthen dynamic-region exclusion, persistent landmark identities across temporary occlusions, and selective descriptor recovery once reference descriptors are owned at birth.

Validate occlusions, reappearance and short-term revisits.

### NAM-A7 — Map management and initialization refinements

Optional refinements on top of A5 continuous replacement: spatial coverage scoring, candidate convergence policies, birth pacing / churn reduction, and optional range-based depth validation.

### NAM-A8 — Runtime optimization and integrated validation

Profile the complete mapper, optimize demonstrated bottlenecks and establish a validated baseline for consumption by STE.

The implementation slices may be subdivided into smaller focused tasks.

## 25. Initial design decision summary

| Aspect | Initial design direction |
|---|---|
| Module organization | Independent NAM module (`src/nam`, `nam_core`) |
| Estimator formulation | Conventional direct-state EKF (not error-state) |
| Navigation state | 13-D `[q_WB, ω_B, p_W, v_W]` scalar-first quaternion |
| Velocity frames | `ω_B` body FLU; `v_W` world ENU |
| Navigation model | Free-motion kinematics; closed-form discrete transition (A2a.2) |
| Discrete Jacobian `F` | Analytical 13×13 of actual `f`, prior-state evaluation (A2a.3) |
| Process noise | Six-input piecewise-constant `α_B`, `a_W`; `G`, `Q_n`, `Q_d` (A2a.4a) |
| Navigation estimator | `NavigationFilter`: owned `x`,`P`; `P⁺=FPFᵀ+Q_d` at prior (A2a.4b) |
| Measurement correction | Joseph + quat cov normalize; XY/XYZ/alt/vel/attitude (A2a.5a–c) |
| Navigation initialization | External att+pos (XYZ or XY+alt); optional v; block-diag P (A2a.6a) |
| Configuration | ROS YAML + typed NamConfig; 50 Hz att schedule; provisional R defaults (A2a.6b0) |
| Temporal orchestration | `NavigationProcessor` owns clock + filter; chronological caller contract (A2a.6b1) |
| Measurement scheduling | Per-modality phase-preserving `MeasurementScheduler`; 50 Hz att / unlimited others (A2a.6b1b) |
| Execution-speed independence | Acquisition-time (and future logical time) only — no wall-clock math (A2a.6b1b) |
| Async buffering | Independent `NavigationMeasurementBuffer`; inclusive watermark; reject-new overflow; provisional 40 ms / 256 (A2a.6b2a) |
| Measurement identity | `(source_id, observation_id)`; pending dup + frontier anti-replay (A2a.6b2a) |
| Historical attitude math | Causal local-`Log_q` WLS at \(t_0\); slope diagnostic; \(\omega=0\); no silent fallback (A2a.6b2b.1a) |
| Historical translation math | Causal CV WLS at \(t_0\); intercept \(p_W\), slope \(v_W\) ENU; XYZ / XY+alt; checked assemble; indep. of vel aiding (A2a.6b2b.1b) |
| Historical collection | Pre-activation bounded collector; native-rate att; buffer→collector; readiness ≠ activation (A2a.6b2b.2) |
| Historical init lifecycle | Modes 0/1; path select; activation pending; block-diag historical \(P\); \(t>t_0\) ordinary processing (A2a.6b2b.3) |
| Damping | Independent isotropic `λ_ω`, `λ_v` [1/s]; default 0 |
| Navigation measurements | External position, attitude, altitude and optional velocity |
| Landmark estimator | Full augmented-state EKF |
| Persistent landmark representation | Cartesian, three states per landmark |
| Landmark capacity | Configurable, initially approximately 100 |
| Primary visual tracking | Sparse pyramidal Lucas–Kanade |
| Landmark recovery | Selective prediction-aided appearance matching |
| Track and landmark identities | Independent lifecycles |
| Dynamic exclusion | Optional timestamped masks |
| Candidate tracks | Outside the EKF state |
| Historical poses | Lightweight bounded external buffer |
| Primary initialization | Delayed visual triangulation |
| Initialization trigger | Configurable minimum parallax |
| Initialization validation | Tracking and geometric checks |
| Candidate convergence filters | Optional experimental enhancement |
| Initial covariance | Conservative lightweight approximation |
| Range-based depth validation | Optional extension |
| Direct range-assisted initialization | Deferred extension |
| Historical stochastic cloning | Deferred |
| Masked landmark retention | Supported |
| Short-term out-of-view retention | Supported |
| Map organization | Bounded local map |
| Camera model (A2b.4) | Undistorted pinhole; fixed `T_AC` from slam-default; payload AHRS pose |
| Visual measurement Jacobians | Analytical `H_R`, `H_m` with normalize chain rule; FD-verified |
| Visual correction (A2b.5) | MappingOnly default; optional FullState; shared complete `S` |
| Visual navigation correction | Disabled by default; optional Mode 1 |
| Runtime optimization | Preserve covariance; exploit structure and bounded resources |

## 26. Open technical decisions

The following decisions require source-code investigation, detailed mathematical design or experimental evidence:

- Real-flight / embedded process-noise and measurement calibration beyond A2b.6b simulation-validated provisional `Sigma_accel=4.0` / `Sigma_alpha=0.25`. Prediction-partition sensitivity (Σdt²) under future camera-time schedules. Historical CV init bias under maneuvering windows. Estimator disable/reset and runtime reconfiguration remain unsupported.
- Operational measurement-noise / reordering-latency tuning (process-noise campaign complete for provisional sim defaults).
- LocalSLAM Mode-0 yaw_at_home / internal-D Euler adapter path.
- Cross-block init covariances from upstream navigation estimators.
- Calibrated historical regression covariance (configured stddevs only today).
- ~~Mapping-only constrained EKF update formulation.~~ **Implemented in NAM-A2b.5** (constrained `K` rows + Joseph; optional FullState).
- ~~Treatment of landmark corrections induced by external navigation updates.~~ **Policy established:** conventional full-state external updates may move landmarks through `P_RM`; not a blocker.
- Camera ROS subscription / NamConfig camera keys (core math uses explicit `CameraModelConfig` today).
- Support for nonzero distortion if a raw distorted stream is required.
- Specific feature detector (A3.3) and further OF retuning beyond A3.2 provisional PyrLK defaults.
- Navigation-assisted vs conventional LK bake-off; visual correction rate policy at large N; SSC/anms license packaging diligence.
- Landmark recovery appearance representation and matching algorithm.
- ~~Geometric outlier-rejection strategy.~~ **Accepted lightweight baseline (QA-A2a R1):** corner-ratio + nav-derived epipolar; RANSAC not required.
- Historical pose-buffer capacity and selection policy.
- ~~Minimum parallax threshold.~~ **Production baseline set** (raw 0.035 rad / filtered 0.045 rad); further retuning deferred.
- Triangulation algorithm and historical observation selection.
- Initial landmark covariance parameters.
- ~~Candidate convergence-filter usefulness and configuration.~~ **Progressive filter accepted** (QA-A1); permissive depth-uncertainty gate remains a known limitation.
- Landmark retention and replacement criteria.
- Map-quality and maturity thresholds.
- Missing-mask policy.
- Downstream uncertainty representation.
- ROS 2 node/component interfaces and message definitions (package `src/nam` and `nam_core` target established in NAM-A1b).
- Numerical accuracy and runtime requirements.

## 27. Design conclusion

NAM shall initially be developed as an independent, bounded, navigation-aided visual mapping module.

The design combines a fully correlated Cartesian landmark EKF with a hybrid visual front end based on efficient optical-flow tracking and selective landmark recovery.

Landmark initialization shall primarily rely on delayed triangulation using a lightweight historical camera-pose buffer, minimum-parallax requirements and geometric outlier rejection.

Optional convergence filtering and range information may improve candidate admission without unnecessarily increasing estimator complexity.

The initial implementation prioritizes simplicity, reliable initialization, persistent local environmental geometry, computational efficiency and reuse of existing VSLAM-drone machinery.

More sophisticated estimation techniques shall be introduced only when justified by experimental evidence.

---

## Appendix A — Version history

| Version | Date | Summary |
|---|---|---|
| 0.1 | 2026-12-16 | Initial technical baseline. |
| 0.2 | 2026-12-17 | Independent-from-scratch development strategy; source-organization and coding-style guidance; NAM-A1 evidence refinements (discrete Jacobian, process-noise units, mapping-only Joseph update, navigation datum semantics, projection/augmentation consistency); NAM-A1b package scaffolding recorded. |
| 0.3 | 2026-12-17 | Direct-state 13-D quaternion navigation foundation; Hamilton scalar-first / body→world conventions; normalization Jacobian and full-covariance transform; independent FD verification policy; prior-state discrete-F requirement; NAM-A2a.1 complete; velocity-frame / damping / process-noise still deferred. |
| 0.4 | 2026-12-17 | World-frame linear velocity; closed-form free-motion transition with isotropic damping (default 0); stable zero-damping integration; quaternion normalize-after-compose contract; NAM-A2a.2 complete; F and process noise deferred to A2a.3/A2a.4. |
| 0.5 | 2026-12-17 | Analytical 13×13 discrete `F` of actual `predict_navigation_state` (multiply / Exp_q / normalize chain rule); small-angle Exp Jacobian consistent with implementation; prior-state FD verification and negative control; substep composition; NAM-A2a.3 complete; process noise deferred to A2a.4. |
| 0.6 | 2026-12-17 | Six-input piecewise-constant acceleration noise; `b(λ,dt)`; acceleration-driven transition; analytical `G` (13×6); `Q_n` / induced `Q_d`; rotational approximation characterized; NAM-A2a.4a complete; integrated `P` prediction deferred to A2a.4b. |
| 0.7 | 2026-12-17 | `NavigationFilter` owns state/covariance; mathematical init with PSD/symmetry validation and quat covariance normalize; integrated `P⁺=FPFᵀ+Q_d` at original prior; zero-interval no-op; NAM-A2a.4b complete; measurements deferred to A2a.5. |
| 0.8 | 2026-12-17 | Common Joseph EKF correction; quaternion+covariance normalize after additive updates; world-frame XY/XYZ position measurements with full PD `R`; optional NIS gating; NAM-A2a.5a complete; altitude/velocity/attitude deferred to A2a.5b/c. |
| 0.9 | 2026-12-17 | Scalar ENU altitude and world-frame velocity updates reusing common Joseph correction; no altitude latching; velocity observation attitude-independent; NAM-A2a.5b complete; attitude measurement deferred to A2a.5c. |
| 0.10 | 2026-12-17 | Relative-quaternion attitude observation; fixed-prior H; right-composed R_theta→R_obs; additive Joseph update; ROS XYZW/RPY compatibility conversions; NAM-A2a.5c complete; init/timing deferred to A2a.6. |
| 0.11 | 2026-12-17 | External-measurement navigation initialization; P_qq from right-composed R_theta; block-diagonal P; world-frame preservation; no duplicate fusion; NAM-A2a.6a complete; timing deferred to A2a.6b. |
| 0.12 | 2026-12-17 | Configuration foundation: nam_params.yaml + NamConfig; permanent configurability; 50 Hz attitude schedule; provisional measurement defaults; ROS file loading deferred to A2a.6c; NAM-A2a.6b0 complete. |
| 0.13 | 2026-12-17 | Chronological NavigationProcessor; int64-ns estimator clock; phase-preserving attitude scheduling; measurement-driven prediction; config R/gating/velocity aiding; temporal diagnostics; NAM-A2a.6b1 complete; async buffering deferred to A2a.6b2. |
| 0.14 | 2026-12-17 | Generic MeasurementScheduler; independent per-modality frequencies (att 50 Hz, others unlimited / 0=unlimited); execution-speed independence; processor failure regressions; NAM-A2a.6b1b complete; next A2a.6b2a buffering. |
| 0.15 | 2026-12-18 | Bounded NavigationMeasurementBuffer; MeasurementIdentity; inclusive watermark / reorder window; reject-new overflow; flush/advance; config params; chronological release into processor; NAM-A2a.6b2a complete; next A2a.6b2b temporal init. |
| 0.15a | 2026-12-18 | Record NAM-A2a.6b2b.0 Mode 1 / A6 historical-init audit and pending 6b2b.1–3 roadmap (no production behavior change). |
| 0.16 | 2026-12-18 | Historical quaternion attitude kernel: `Log_q`, WLS, causal local-angle regression; config keys; NAM-A2a.6b2b.1a complete; next 6b2b.1b. |
| 0.17 | 2026-12-18 | Historical position/velocity kernel: uniform CV WLS at \(t_0\); XYZ and XY+altitude paths; shared readiness; provisional config; NAM-A2a.6b2b.1b complete; next 6b2b.2. |
| 0.18 | 2026-12-18 | Bounded HistoricalNavigationCollector; native-rate attitude; capacities; readiness orchestration; checked split assemble; NAM-A2a.6b2b.2 complete; next 6b2b.3. |
| 0.19 | 2026-12-18 | Historical init assembly + NavigationLifecycle; modes/path/activation; block-diag historical P; NAM-A2a.6b2b.3 complete; next 6c. |
| 0.20 | 2026-12-18 | ROS 2 adapter (`nam_ros`, `nam_node`): validated immutable parameters, conversions, odometry with propagated covariance, enable service / lifecycle state, no activation flush; NAM-A2a.6c complete; next 6d. |
| 0.21 | 2026-12-18 | Record NAM-A2a.6d.0 Webots integration audit: live payload aiding gap, altitude datum paths, frame overrides, LS nav-only limits, provisional sim noise as references only; GO for 6d.1. |
| 0.22 | 2026-12-18 | NAM-A2a.6d.0b: reuse legacy GPS+σ model via opt-in unified payload pubs; webotbridge co-run incompatible; demote truth-only bridge. |
| 0.23 | 2026-12-18 | NAM-A2a.6d.1: common seeded nav measurement in unified sensors/ROS; identical MC+FW topics; nam_sim_params + smoke harness; Gates A–C PASS. |
| 0.24 | 2026-12-18 | NAM-A2a.6d.2: MC/FW × rigid/nonideal-stabilized rectangle validation; exact-ns association; Sigma_accel ablation evidence; GO for A2b. |
| 0.25 | 2026-12-19 | NAM-A2b.0: augmented ownership recommendation (generalize `NavigationFilter`); structured prediction; augmentation/removal contracts; mapping-only Joseph policy; LocalSLAM reuse matrix; A2b.1–A2b.6 roadmap; triangulation correlation limits; GO for A2b.1. |
| 0.26 | 2026-12-21 | NAM-A2b.1: dynamic `NavigationFilter` ownership; landmark IDs; nav/aug accessors; N>0 guards; +10 tests; clarifications (LocalSLAM P_MR cross-block, Joseph complexity, camera quat); GO for A2b.2. |
| 0.27 | 2026-12-21 | NAM-A2b.2: structured augmented prediction; low-rank Joseph external correction; prior-state F/Q; indirect landmark updates; removed temporary N>0 guards; +8 tests; GO for A2b.3. |
| 0.28 | 2026-12-21 | NAM-A2b.3: general and navigation-dependent landmark augmentation; PSD joint validation; capacity; single/batch removal; +4 predecessor + 9 A2b.3 tests; GO for A2b.4. |
| 0.29 | 2026-12-21 | NAM-A2b.4: camera pose/projection; analytical visual Jacobians + FD; rigid + nonideal stabilized payload AHRS semantics; +20 tests; GO for A2b.5. |
| 0.30 | 2026-12-21 | NAM-A2b.5: MappingOnly default + optional FullState visual correction; structured C/S; low-rank Joseph; config params; +12 tests; GO for A2b.6. |
| 0.31 | 2026-12-21 | NAM-A2b.6: Synthetic validation harness; A0/A/B/C campaign S0–S4; navigation independence; N=100 integration; +9 gtests; GO for A3 front end. |
| 0.32 | 2026-12-21 | NAM-A2b.6b: process-noise tuning; common provisional `Sigma_accel=4.0` / `Sigma_alpha=0.25` / λ=0; Webots MC/FW×mounts; YAML promotion; mapping regression; +7 gtests; GO for A3.0. |
| 0.33 | 2026-12-21 | NAM-A3.0: hybrid OF-first front-end architecture; LocalSLAM reuse matrix; TrackId/LandmarkId lifecycle; selective recovery; camera-time/Σdt² requirements; A3.1–A3.7 roadmap; GO for A3.1 (docs only). |
| 0.34 | 2026-12-21 | NAM-A3.1a.0: LS k1/k2 distortion audit; proj-Jac evaluation defect; inverse validity; raw-image requirement; GO for A3.1a.1 (docs + diagnostics only). |
| 0.35 | 2026-12-21 | NAM-A3.1a.1: nam_core radial k1/k2; axis-safe J_d; J_proj composition; safeguarded inverse + bearing; Modes 0/1; synthetic distorted map; OpenCV-free core; GO for A3.1b. |
| 0.36 | 2026-12-21 | NAM-A3.1b: nam_visual; CameraInfo raw/rectified; cached radial domain; ROS image ingest; Plot2 diag; live MC/FW×mounts; nav independence; GO for A3.2. |
| 0.37 | 2026-12-21 | NAM-A3.2: PyrLK kernel in nam_visual; FB validation; OF config; identity/frame-pair policy; native distorted tracking; fail-closed invalid calib; quantitative nav independence; sequence+compute char; GO for A3.3. |
| 0.38 | 2026-12-21 | NAM-A3.3: mask-aware GFTT; composite exclusions; TrackId registry + history; VisualFrontend; hist-mode nav independence; distorted Gate P closure; GO for A3.4a. |
| 0.39 | 2026-12-21 | NAM-A3.4a: camera-time prior (temporary default); chronological camera events; committed vs temporary characterization; ∑dt² partition; GO for A3.4b. |
| 0.40 | 2026-12-22 | NAM-A3.4b: map-aware orchestration; pending frames; mapped tracks; projections/exclusions; optional assisted LK; GO for A3.5. |
| 0.41 | 2026-12-22 | NAM-A3.5: camera-time projection uncertainty; selective ORB ownership; bounded recovery; target-mask; GO for A3.6a. |
| 0.42 | 2026-12-22 | NAM-A3.6a.1: regular 50 Hz estimator cycle; latest-eligible ≤1 modality/cycle; predict-to-acq + tail; causal camera priors; retain `GQGᵀ` + Σ_a/Σ_α; GO for A3.6b. |
| 0.43 | 2026-12-22 | NAM-A3.6b: VisualFrame modality; Alt B temporary-associate + conditional commit; sequential MappingOnly EKF reuse; `Visual_correction_enable`; controlled map refinement; CONDITIONAL GO for A3.7 (live/Plot2). |
| 0.44 | 2026-12-22 | NAM-A3.7: image-driven map refinement; diagnostic inject; live MC/FW mapped correction; MappingOnly invariance; compute bounds; A3 phase closed; **GO for NAM-A4**. |
| 0.45 | 2026-12-22 | NAM-A3.8: joint VisualFrame EKF (common prior, structured C/S, MappingOnly block downdate); supersedes sequential production correction; LocalSLAM-matched compute; dense Joseph validation; **GO for NAM-A4** retained/confirmed. |
| 0.46 | 2026-12-22 | NAM-A4: autonomous delayed triangulation; pose history; grouped augment; empty-map mapping profile; **GO for NAM-A5**. |
| 0.47 | 2026-12-22 | NAM-A5: motion-aware soft priority; landmark retention/removal; capacity-driven grouped replacement; sustained MC/FW continuous mapping; **GO continuous local mapping**. |
| 0.48 | 2026-12-22 | NAM-QA-BASELINE: promote A1 progressive + A1c tilt 0.03 + A2a R1 corner/epipolar into `nam_params` / defaults; init-only QA overlay; residual outliers / timing / reassociation still open. |

This document shall evolve alongside implementation and validation while preserving the high-level architectural boundaries established by ADR-ATP-001.