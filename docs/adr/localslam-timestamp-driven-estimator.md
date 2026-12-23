# ADR — Timestamp-Driven LocalSLAM Estimator Architecture

**Status:** **Production default** (TIME-D2, 2026-12-04); **delayed horizon + bounded retention** **promoted** (TIME-E5, 2026-12-05) after **TIME-E3/E4** validation
**Scope:** LocalSLAM execution and temporal semantics  
**Project:** VSLAM-drone  
**Predecessors:** LSLAM-TIME-A1 … TIME-D1, TIME-E1
**Revisions:** TIME-D2 — gap reject without clamp; retire leftover timing keys; TIME-D1 promoted timestamp-driven UAV cycle and retired wall-clock prediction; **TIME-E1a** — delayed estimation horizon, bounded per-modality retention, latest-eligible cycle selection (supersedes incompatible E1 recommendations; see §21)

Production configuration and execution summary: [`docs/contracts/localslam_timing.md`](../contracts/localslam_timing.md).  
Evidence: B3e.2c, C1a, C1b, C3 (no rewrite of historical reports).

**TIME-C3 limitation:** Global mapping and visual loop closure ran with
**Local pose writeback OFF**. Active Slam_feedback under this cycle remains
unvalidated.

Sections below retain the original architectural argument. Implementation
details that still mention `Prediction_time_source: wall` as a live option
are **historical**; D1 retires that path. UAV `noise_driven` is timestamp-driven
only.

## 1. Context

LocalSLAM currently evolves the EKF using **wall-clock** prediction intervals capped by `Mono_cam_frame_period`, while measurement acquisition timestamps mainly drive association and keyframe metadata. There is **no authoritative physical state timestamp**. Cap activation **discards** elapsed prediction time within a step without a recovery ledger. Measurements update the state after wall prediction rather than after propagation to measurement time. Latest-value buffering and fixed modality priorities cause large overwrite rates (TIME-A2: attitude ~90%; rectangle frames ~21%; hover frames ~70%). Synchronous visual work can last several camera periods (visual p95 ≈ period; peaks ~2–9×).

These behaviors support live Webots missions at acceptable ATE under nominal conditions, but they **couple estimation to execution pacing**, prevent reliable paced vs maximum-speed offline equivalence, and complicate simulation / bag / hardware generalization.

Evidence (do not re-audit here):

| Pack | Role |
|---|---|
| [`docs/evidence/lslam_time_a1/`](../evidence/lslam_time_a1/) | Static temporal / execution audit; F2 recommendation |
| [`docs/evidence/lslam_time_b0/`](../evidence/lslam_time_b0/) | Opt-in diagnostics; cap accounting contract |
| [`docs/evidence/lslam_time_a2/`](../evidence/lslam_time_a2/) | Nominal Webots baseline (minimal matrix) |
| [`docs/evidence/vslam_tools_replay_a1/`](../evidence/vslam_tools_replay_a1/), [`…/a1b/`](../evidence/vslam_tools_replay_a1b/) | Bag replay contracts; wall prediction vs playback |

**A2 measurement limitations (do not block this ADR):** no contention run; camera-rate deferred; diag overhead not isolated; CPU from shared `component_container`; straight ATE outlier; limited rectangle repeats.

## 2. Architectural decision

LocalSLAM shall evolve toward a **timestamp-driven continuous–discrete EKF** with:

1. One **authoritative estimator state** (vector, covariance, physical state time, session/epoch).
2. One **state mutation owner** (existing LocalSLAM worker / component).
3. One **straightforward measurement processing rule:** obtain next accepted measurement → predict to its acquisition time → update → commit state time → publish as appropriate.
4. A **common internal measurement representation** independent of Webots, hardware, bag, or offline reader transport.
5. **Bounded** buffering and **explicit** selection policies (no silent accidental loss offline).

**Accepted direction (A1 F2 core):** measurement-driven prediction and updates.  
**Not accepted as immediate core:** F1 alone (logical clock swap without meas alignment), F3 independent extrapolation engines, F4 elaborate reorder frameworks, parallel visual pipelines, multi-timeline filters.

Complexity beyond the three logical components below is **deferred** unless a mandatory current requirement cannot be met otherwise.

## 3. Requirements classification

### 3.1 Mandatory current requirements

- Timestamp-driven estimation with physically consistent prediction and updates.
- Complete elapsed-time propagation (no unaccounted truncation).
- Shared production estimation algorithms across environments.
- Simulation compatibility; independently recorded dataset / bag compatibility.
- Simple bounded buffering; deterministic offline selection and order.
- Maximum-speed offline execution with **equivalent** estimation to paced offline.
- Estimation and computational non-regression vs TIME-A2 directional bands.
- Preserve existing GlobalSLAM integration contracts.

### 3.2 Future architectural compatibility (must not block)

UAV hardware, embedded constraints, real-time latency, variable sensor rates, asynchronous delivery, bounded resources, later compute optimizations (e.g. parallel visual).

### 3.3 Explicitly deferred

Advanced clock sync frameworks; strict RT deadline scheduling; historical rollback / OOS reprocessing; multiple authoritative timelines; independent odometry extrapolation engines; parallel visual pipelines; sophisticated adaptive scheduling; embedded-specific optimization; GlobalSLAM execution redesign; deterministic GS worker scheduling.

## 4. Accepted principles

- Simplicity, physical temporal correctness, robustness, efficiency, maintainability.
- Bounded resource use; source-independent estimation math.
- Deterministic offline execution.
- Prefer one state, one mutation owner, one processing loop.
- Introduce mechanisms only when justified by demonstrated requirements (**complexity on demand**).
- Do **not** design a general-purpose sensor scheduling or clock-sync framework inside LocalSLAM.
- Avoid unnecessary nodes, worker threads, state copies, dual timelines, and complex policies.

## 5. Minimal component responsibilities

Logical only — **prefer retaining** the existing LocalSLAM process / composable node. Do not add deployment boundaries without justification.

| Component | Responsibility |
|---|---|
| **A. Measurement input and buffering** | Receive from any transport; normalize to common `Measurement`; validate; preserve acquisition time; bounded buffer / order / selection |
| **B. Timestamp-driven estimator** | Init; authoritative \(x,P,t_\mathrm{state}\); predict to meas time; updates; visual; landmarks; KF; GS correction apply |
| **C. Output publication** | Odometry, paths, landmarks, KF snapshots, viewers, diagnostics — stamps consistent with \(t_\mathrm{state}\) (or documented KF image time) |

Transport (ROS subscriptions, bag play, dataset reader) stays **outside** estimation mathematics.

## 6. Common measurement interface

Minimal conceptual payload (reuse existing internal `DATA` / modality structs where suitable):

- Measurement type (frame, attitude, alt, range, …).
- Acquisition timestamp (compatible domain after input-boundary normalization).
- Payload.
- Stable ordering key for equal-timestamp deterministic tie-break (e.g. modality rank + sequence).

**Accepted:** Keep ROS-specific conversion and calibration at the input boundary.  
**Candidate:** Integer nanoseconds for internal state time with adapters to existing ms APIs — **only if** ms truncation is shown to break determinism or association; otherwise retain ms with documented precision.  
**Rejected:** Generic multi-sensor middleware or plugin framework in LocalSLAM.

## 7. Authoritative temporal state contract

**Authoritative state:** \(x\), \(P\), \(t_\mathrm{state}\) (same physical instant), plus existing session / epoch identity.

| Concept | Meaning | Must drive EKF propagation? |
|---|---|---|
| Measurement time \(t_m\) | Physical acquisition | Yes (target of prediction) |
| Estimator time \(t_\mathrm{state}\) | Instant of \(x,P\) | Yes (source of prediction) |
| Execution time | Wall / compute / playback pacing | Profiling and pacing only — **not** physical \(\Delta t\) |

### Fundamental processing rule

1. Obtain next accepted measurement.  
2. Read \(t_m\).  
3. Predict from \(t_\mathrm{state}\) to \(t_m\) (complete interval).  
4. Apply measurement update.  
5. Commit \(x,P,t_\mathrm{state}:=t_m\) (or equal-stamp policy).  
6. Publish outputs as appropriate.

### Simple policies (accepted direction; exact constants in B1/B2)

| Case | Policy direction |
|---|---|
| Initialization | \(t_\mathrm{state}\) set at first successful init measurement time |
| Equal \(t_m\) | Deterministic tie-break by modality priority then sequence |
| Invalid / missing \(t_m\) | Reject measurement; count as invalid (not overwrite) |
| Late (\(t_m < t_\mathrm{state}\)) | Reject; no rollback |
| Long gap | Propagate full \(\Delta t\); optional numerical substeps (see §8) |
| Reset / epoch | Clear buffer; invalidate prior-epoch measurements; new \(t_\mathrm{state}\) |
| Clock discontinuity | Detect large \(t_m\) jump; reset or re-init path (document threshold in B1) |
| End-of-dataset | Drain buffer under same selection policy; flush diagnostics |

No historical state rollback; no second authoritative timeline.

## 8. Prediction integration policy

**Accepted:** Eliminate unaccounted elapsed prediction-time truncation. Physical \(\Delta t = t_m - t_\mathrm{state}\) (after domain conversion) is fully accounted.

**Candidate (choose in TIME-B2 with focused math tests):**

| Option | When preferred |
|---|---|
| **Single prediction** over full \(\Delta t\) | If existing transition / Jacobians / process noise remain valid for observed \(\Delta t\) ranges |
| **Bounded substeps** covering \(\sum \Delta t_i = \Delta t\) | If large gaps violate linearity / noise discretization assumptions |

Substeps **are not** assumed equivalent to one large step; pick the simplest approach that preserves existing mathematics and numerical stability.

**Accepted:** Separate **`Pred_dt_max`** (numerical / process-noise integration bound) from **`Mono_cam_frame_period`** (camera acquisition / visual timing). Do not silently reuse the camera period as a physical time-discard cap.

**Accepted:** Zero-duration prediction when \(t_m = t_\mathrm{state}\) (update only).  
**Deferred:** Elaborate ODE / multi-rate integration frameworks.  
**Preserve:** Existing process models and noise tuning unless focused tests prove a necessary change.

**Focused tests before implementation:** Jacobian / \(Q\) consistency vs \(\Delta t\); long-gap stability; zero \(\Delta t\); comparison of 1-step vs N-substep trajectories on synthetic sequences.

## 9. Measurement buffering and ordering

**Accepted candidate:** Small bounded buffer with **timestamp order** and deterministic tie-break; capacity fixed and documented.

| Mode | Direction |
|---|---|
| Offline / dataset | Prefer **direct ordered delivery** (no accidental loss from playback speed) |
| Simulation / live | Optional **small reorder window** \(W\) (ms) for normal async delivery; then release in order |
| Overload | Explicit drop / reject with counters — not silent latest-only overwrite as the only policy |

**Distinguish:**

1. Intentional algorithmic selection (e.g. attitude decimation).  
2. Invalid rejection.  
3. Accidental loss (forbidden offline under declared bounds).  
4. Explicit overload drop.

TIME-A2 showed ~90% attitude overwrite under latest-value buffering — **accepted:** replace accidental decimation with an **explicit deterministic attitude selection policy** (e.g. keep newest within window, or max rate \(f_\mathrm{att,max}\)) that is identical for paced and max-speed offline.

**Frame selection:** Prefer consuming the next accepted frame in order; do not assume every high-rate attitude update is required.

**Range ↔ image association:** Preserve existing association semantics where compatible; define a **simple deterministic** policy for range after image \(t_m\) (prefer reject-late or associate next frame — **no** large future-data buffer). Exact rule is a **candidate** for B3 with A2/regression checks.

**Rejected:** Unbounded FIFOs; sophisticated adaptive schedulers; OOS reprocessing.

## 10. Simulation and offline execution

Same production `estimator.process(measurement)` for all sources.

Conceptual offline (not a prescribed API):

- **Max-speed:** pull next → `process` (no wait).  
- **Paced:** wait until playback time ≥ \(t_m\) → `process`.

Same logical sequence and selection policy ⇒ equivalent estimation (§15).

**Accepted:** Direct dataset delivery is a first-class deterministic path.  
**Accepted:** Native `ros2 bag play` remains a useful integration option but must not be the sole deterministic contract (REPLAY-A1b).  
**Not in this ADR:** Implementing the replay tool (separate slice).

Simulation may keep existing ROS subscriptions into component A.

## 11. Worker execution

**Accepted direction:** Replace wall-paced 1 ms empty polling with **measurement-triggered** (or equivalent low-overhead wake) processing of the ordered buffer — still **one** estimator owner / loop.

**Accepted:** Keep **synchronous visual** processing initially.  
**Deferred:** Parallel visual pipelines (justify with profiling later; A2 shows cost but not a mandate to rethread now).  
Do not redesign temporal semantics, visual algorithms, and threading simultaneously.

## 12. Output semantics

**Accepted initially:** Publish the latest **authoritative** state with header / meta stamp derived from \(t_\mathrm{state}\) (and KF image acquisition stamps as today where required).

| Topic | Direction |
|---|---|
| Odometry | Authoritative \(x,P\) at \(t_\mathrm{state}\); uncouple rate from wall prediction throttle |
| KF / landmarks / paths | Preserve message types; temporal consistency of pose↔image |
| Plot2 / RViz | Preserve interfaces; rate may become measurement-driven |

**Deferred:** Independent output extrapolation / predicted odometry engines (document as **future hardware** extension if fixed-rate consumers require it — A1 F3).

## 13. Lifecycle

Preserve existing enable / disable / reset / EstimatorReference / session–epoch interfaces where practical.

Reset must clear authoritative temporal state and pending measurements; previous-epoch data must not affect the new epoch.

Offline: future replay tool owns lifecycle by default; recorded operator commands not required for dataset success (REPLAY-A1b).

## 14. GlobalSLAM compatibility

**Preserve:** Atomic KF image+pose; `source_stamp_valid` / image time; session / epoch; EstimatorReference; correction handshake; suspend/commit watermarks; reset/rebase; async GS workers.

**Boundary:** Correction application remains **serialized** on the LocalSLAM mutation owner (same as today). Spatial state update under correction; \(t_\mathrm{state}\) handling:

- **Accepted default:** Corrections do **not** invent a new physical time; they update pose / map-related state at **current** \(t_\mathrm{state}\) unless a concrete incompatibility is found.  
- Optional metadata may later label KF pose snapshot \(t_\mathrm{state}\) vs \(t_\mathrm{image}\) without breaking GS identity (A1).

**Deferred:** GMAP/BA/CLOOP redesign; deterministic GS scheduling; full-system paced/max-speed equivalence with async GS feedback. Validate playback determinism **LocalSLAM-only** first (TIME-C2 then TIME-C3).

## 15. Deterministic offline execution contract

For identical dataset, config, initial state, and selection policy: paced ≡ max-speed on:

Accepted measurement identities and order; prediction intervals; selection decisions; feature / landmark / KF decisions; \(x,P\) within numerical tolerances; trajectory / map equivalence.

Investigate nondeterminism: RNG seeds, feature extractors, unordered containers, FP, async corrections.

**Accepted:** Same OS / library build for deterministic claims; **not** bitwise across hardware / BLAS versions.  
Document comparison criteria in TIME-C2 (e.g. trajectory RMSE / state max abs error bands — set from experiments, not invented here).

## 16. Validation and acceptance

### Mandatory temporal correctness (independent of A2 performance)

1. Explicit \(t_\mathrm{state}\).  
2. No unaccounted prediction-time loss.  
3. Updates aligned with acquisition time.  
4. Deterministic offline selection / order.  
5. No accidental offline measurement loss within bounds.  
6. Consistent state / covariance / output timestamps.  
7. Bounded buffering.

### Estimation / compute non-regression (directional; A2)

Use A2 bands as **preliminary** guards — no rigid invented thresholds. Deferred A2-05/06/07 remain validation debt where relevant ([`NON_REGRESSION_CRITERIA.md`](../evidence/lslam_time_a2/NON_REGRESSION_CRITERIA.md)).

### Prioritized future experiments

1. Deterministic timestamp / prediction unit tests.  
2. Nominal Webots regression.  
3. Variable sim real-time factor.  
4. Identical dataset 0.5× / 1× / 2×.  
5. Identical dataset max-speed.  
6. Sensor rate changes.  
7. Delayed / invalid / OOO handling.  
8. Repeated deterministic offline runs.  
9. LocalSLAM + GlobalSLAM enabled.

Embedded hardware benchmarking deferred.

## 17. Implementation roadmap

| Slice | Content |
|---|---|
| **TIME-B1** | Timestamp representation; \(t_\mathrm{state}\) contract; shadow logging vs wall (behavior optional flag) |
| **TIME-B2** | Meas-aligned prediction + full \(\Delta t\); `Pred_dt_max` vs camera period; math unit tests |
| **TIME-B3** | Measurement-time worker; bounded ordered buffer (transitional); late reject; lifecycle clears |
| **TIME-B3d** | Latest-value real-time delivery; shared acquisition-timestamp frequency selection; `Measurement_ingress_mode` |
| **TIME-B3e** | Logical-time prediction (superseded by B3e.2b conventional cycle) |
| **TIME-B3e.2b** | Source-agnostic **regular EKF cycle**: predict then bounded multi-modality correction; output throttled by `Max_freq_output` |
| **TIME-B3f** | ~~Deterministic controlled delivery~~ **Deferred** until a concrete requirement (not on immediate roadmap) |
| **TIME-C1** | Temporal invariants + Webots estimation/compute regression vs A2 |
| **TIME-C2** | Paced vs max-speed offline equivalence (controlled dataset delivery) |
| **TIME-C3** | GlobalSLAM KF / correction / lifecycle compatibility |

### Measurement delivery policies (B3c.3 / B3d)

- **Independent real-time delivery** (hardware, ROS sim, rosbag at real-time): latest-value **one pending slot per modality**; newer replaces older; stale out-of-order rejected; intentional decimation at ingress via configured min intervals; computational overwrites permitted and diagnosed.
- **Controlled deterministic delivery** (future / B3f-class): deferred; standard ROS bag playback is an independent real-time measurement producer using the same estimator, not a separate execution mode.
- **`MeasOrderedBuffer`**: transitional reference for B3c.2 comparisons — **not** the final architecture.
- **Webots / sim**: independent measurement producers; same real-time policy; no estimator-controlled simulation pacing; selection uses acquisition time, not simulation RTF.

Shared estimation: one worker, one `ekf_step`, one authoritative state — **no** duplicate EKF implementations.

**TIME-B3e.2b conventional regular cycle:** On `noise_driven`, each enabled worker iteration runs `run_regular_ekf_cycle()`:

1. **Due gate (entire cycle):** `regular_cycle_is_due(logical)` using \(\Delta t_\mathrm{avail} \ge 1/\texttt{Max\_freq\_output}\); otherwise CPU poll only (no correction).
2. **Cycle window:** if \(\Delta t_\mathrm{avail} > \texttt{Pred\_meas\_max\_gap\_s}\), abort (do not clamp). Otherwise `cycle_end = logical`.
3. **Bounded correction phase:** `getDataBoundedCorrection(excluded, max_acq_ns=cycle_end)`; align via `propagate_authoritative_state_to_time` before each correction when `meas_t > state`; zero corrections valid.
4. **Tail prediction:** propagate to `cycle_end` if needed; cycle completes only with successful positive-time propagation.
5. **Output:** `publish_post_ekf_cycle()` after completed cycle and physical-time throttle (`should_publish_regular_output`).

Logical clock: **`RCL_ROS_TIME`** (`read_logical_physical_time_ns`). Hardware, Webots, and future real-time rosbag playback share this path. No enabled-worker arbitrary sleeps (`cv_dat_` wait, 200 µs idle sleep removed). `Prediction_only_enable` retired (must be false).

**TIME-D1:** UAV `noise_driven` is timestamp-driven only. Wall-clock
noise-driven prediction is **retired** (`Prediction_time_source` leftover
must be `measurement`). Other process models (`differential_robot`,
`odometry_vw_robot`) and unused quaternion prediction are **not removed**.
They are marked **needs timing-architecture update**.

Defer parallel visual, F3 extrapolation, and embedded scheduling until measured need.

## 21. TIME-E1a — Delayed horizon and bounded retention (approved intent)

**Evidence:** TIME-E1, REPLAY-CONTRACT-A1. **Specification:** `docs/evidence/lslam_time_e1a/REPORT.md`.

### 21.1 Superseded E1 recommendations (do not implement)

| E1 recommendation | E1a decision |
|---------------------|--------------|
| Oldest eligible measurement per modality | **Latest** eligible per modality within the cycle window |
| Nearest-neighbor range–image pairing / range history | **Preserve** existing latch association |
| Separate range-sync implementation slice | **Deferred**; observability only |
| Strategy 2 forward-predicted odometry | **Deferred** |

### 21.2 Delayed estimation horizon

Parameter **`Estimation_delay_s`** (physical seconds; **0** = current D1 behavior).

\[
t_\mathrm{horizon} = t_\mathrm{logical} - \texttt{Estimation\_delay\_s}
\]

**`cycle_end := t_horizon`**. Tail prediction to **`t_horizon`**. Gap abort on **`t_horizon - t_state`**. No stamp rewrite; no rollback; no bag-specific mode. **Production default 0.125 s** (TIME-E5); **`0`** retains zero-delay horizon for experiments and regression.

### 21.3 Bounded retention

Fixed capacity per modality (UAV experimental: attitude **8**, frame **4**, range **4**, altitude **4**). Retention supports eligibility, not lossless processing. Overflow policy: drop **furthest-future** sample first (E1a REPORT §4).

### 21.4 Cycle selection

At due cycle: select **latest** eligible \(t_\mathrm{acq}\) per modality in \([t_\mathrm{state}, t_\mathrm{horizon}]\); execute in chronological order; purge \(t_\mathrm{acq} < t_\mathrm{state}\) after selection; at most one correction per modality.

### 21.5 Attitude / range / output

**`Attitude_meas_min_interval_ms`** at admit (**production 33.333 ms**, ~30 Hz). **Preserve** range latch association and Strategy **1** output stamps (**`t_state`**, not logical).

### 21.6 Roadmap

**TIME-E2** horizon + retention — **shipped** (see `docs/evidence/lslam_time_e2/REPORT.md`); **TIME-E3** native dataset validation; **TIME-E4** Webots non-regression.

**Implementation gate:** **Closed (TIME-E5).** Production UAV defaults: `Estimation_delay_s: 0.125`, `Attitude_meas_min_interval_ms: 33.333`, `Max_freq_output: 33`.

## 22. TIME-E5 — Production timing promotion (2026-12-05)

**Evidence:** `docs/evidence/lslam_time_e5/REPORT.md`; predecessors E3 (native replay), E4 (Webots D3 + GlobalSLAM).

Promoted validated timing into `localslam_params.yaml`, UAV `config/quad_params_*.yaml`, and C++ parameter declarations. Historical `localslam_time_e3_experimental.yaml` retained for archived reproduction only. **No** estimator mathematics, buffer capacities, or range-gate changes in this slice.

**Superseded for active deployment:** treating delayed horizon as optional overlay-only; production default `Estimation_delay_s: 0`.

## 18. Complexity justification

Beyond the three logical components, the **only** accepted increments are:

- Explicit \(t_\mathrm{state}\) and meas-aligned predict (required for physical consistency and offline parity — A1/A2/REPLAY).  
- Latest-value real-time slots → **bounded per-modality retention** (TIME-E2 production).  
- Shared timestamp frequency selection at admit (`Attitude_meas_min_interval_ms`).  
- Optional small live reorder window \(W\) (candidate; only if async delivery without it fails C1).  
- Optional numerical substeps / `Pred_dt_max` (candidate; only if single-step \(\Delta t\) fails math tests).

Anything else in §3.3 remains deferred.

## 19. Remaining questions

| Class | Question |
|---|---|
| Mathematical | Single-step vs substep prediction for production \(\Delta t\) range? Exact \(Q(dt)\) validity? |
| Candidate | Internal ns vs ms? Reorder window \(W\) magnitude? Attitude max-rate policy numbers? |
| Range/image | Deterministic association when range arrives after image \(t_m\)? |
| Runtime | Straight-flight ATE outlier cause? Contention impact on caps/overwrites (A2-05)? |
| Future | When (if ever) F3 output extrapolation is required for UAV control consumers? |

## 20. Decision summary

| Decision | Status |
|---|---|
| F2 measurement-driven core | **Accepted** |
| Three logical components in one LocalSLAM process | **Accepted** |
| Authoritative \(t_\mathrm{state}\); execution time ≠ propagation | **Accepted** |
| Full \(\Delta t\) accounting; separate `Pred_dt_max` | **Accepted** |
| Bounded timestamp buffer + explicit selection | **Accepted** (E1a: fixed-capacity per modality + delayed horizon) |
| Sync visual; one mutation owner | **Accepted** |
| Authoritative output stamps; defer F3 | **Accepted** (E1a: publish delayed \(t_\mathrm{state}\), not logical) |
| Delayed horizon `Estimation_delay_s` | **Production** (default **0.125**; **0** supported) |
| Latest-eligible per-modality cycle selection | **Implemented** |
| Preserve GS contracts; LSlam-only determinism first | **Accepted** |
| Substeps / reorder window / ns time | **Candidates** |
| Parallel visual / RT schedulers / rollback | **Deferred** |

**Implementation gate (TIME-D2):** UAV timestamp-driven **cycle** is in production.
**TIME-E2:** Delayed horizon and bounded retention implemented (§21). REPLAY tool exists; **TIME-E3+** runtime validation.