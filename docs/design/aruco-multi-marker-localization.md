# ARUCO-DESIGN-001 — Multi-Marker Detection, Localization and Tracking

**Project:** VSLAM-drone (EKF-MonoSLAM-Range-To-Base)  
**Related architecture:** ADR-ATP-001 — Modular Aerial Target Perception Architecture  
**Intended production environment:** UAV Accelerator  
**Version:** 0.2  
**Date:** 2026-12-23  
**Status:** Living technical design — geometric measurement and direct-state pose EKF consolidated (documentation only)

---

## 1. Purpose and document status

This document establishes the technical design of an independent ROS 2 module for multi-marker ArUco detection, metric localization and temporally consistent tracking.

The module is initially motivated by the January 2027 Drone–Robodog demonstration of the UAV Accelerator project. Nevertheless, its architecture shall provide a reusable foundation for marker-based target localization, tracking and revisit prediction.

This document consolidates objectives, interface context, logical architecture, mathematical formulation, software principles and unresolved decisions.

Unlike an accepted architecture decision record, this document is intentionally evolutionary. Technical decisions may be revised as implementation progresses and experimental evidence becomes available.

Changes should be motivated by demonstrated requirements, identified limitations or measurable improvements rather than speculative complexity.

**Documentation only for this design stream.** It does not implement the module, scaffold a package, or finalize every remaining mathematical and software design decision.

Decision status language used throughout:

| Label | Meaning |
|---|---|
| **Established** | Accepted requirement or design principle for subsequent slices |
| **Candidate** | Preferred approach under consideration; not frozen |
| **Open** | Unresolved; must not be silently treated as decided |
| **Superseded** | Previously considered; no longer the baseline |

---

## 2. Module objectives

The module shall detect ArUco markers in calibrated monocular imagery, estimate their metric three-dimensional poses and maintain temporally consistent estimates of multiple targets.

Principal objectives:

- Detect and identify multiple markers in a single image.
- Estimate metric camera-relative marker **pose** (position and orientation) from known marker size.
- Express marker poses in a common navigation / map frame using external vehicle pose.
- Maintain independent, temporally smoothed pose estimates per marker identity.
- Retain previously observed static markers when they leave the field of view.
- Expose a session-oriented ROS 2 action interface for start/stop and accumulated results.
- Remain transferable between VSLAM-drone and UAV Accelerator without redesigning the detector or estimator core.

The UAV navigation solution is an **external input**. The module does **not** estimate the UAV pose jointly with target poses.

---

## 3. Development and integration strategy

### 3.1 Independent development (Established)

- The module shall initially be developed and validated independently inside VSLAM-drone.
- UAV Accelerator is the intended production integration environment.
- Production interface requirements shall guide development.
- Lightweight compatibility adapters may be implemented in VSLAM-drone where necessary to emulate UAV Accelerator interfaces.
- The core detector and estimator implementation should remain unchanged when transferred between repositories.
- The module shall **not** depend on LocalSLAM, GlobalSLAM or NAM estimator execution.
- Existing implementations may serve as technical references or provide reusable utilities when individually justified (e.g. coordinate conventions, camera model helpers, Plot2 diagnostics).

### 3.2 Relationship to existing modules (Established)

| Module | Relationship |
|---|---|
| LocalSLAM / GlobalSLAM | No estimator dependency; may be inspected as technical references only |
| NAM | No estimator dependency; independent package ownership |
| ADR-ATP-001 VDT / STE | Related aerial-perception context; this module is a distinct marker-based capability, not a NAM extension |

Do not modify LocalSLAM, GlobalSLAM or NAM design documents or production source as part of ArUco development unless a later, explicitly scoped reuse decision requires a shared utility extraction.

### 3.3 Transferability (Established)

Adapters, message remapping and provisional actions may differ between repositories. Geometric localization, track estimation and marker-identity association shall remain in a ROS-independent core.

---

## 4. Scope

### 4.1 Initial capabilities (Established for January-oriented baseline)

The module shall support:

- Processing calibrated monocular camera images (rectification not mandatory; see §7.3).
- Detecting multiple ArUco markers within the same image.
- Identifying individual markers by decoded IDs.
- Estimating metric camera-relative marker **poses** (translation and rotation).
- Transforming marker poses into a common navigation reference frame.
- Maintaining independent pose estimates for multiple markers.
- Smoothing marker pose estimates over successive observations via a direct-state EKF bank.
- Maintaining internal state covariance estimates (\(7 \times 7\) per track).
- Retaining previously detected static markers when they leave the camera field of view.
- Starting and stopping detection sessions through a ROS 2 action.
- Reporting accumulated marker detections.

### 4.2 Extensibility objectives (Candidate / future)

The architecture should accommodate, without requiring January-demo delivery of all items:

- Larger marker pose changes and explicitly dynamic targets.
- Target linear / angular velocity estimation and directional motion prediction (**deferred**; not in the v0.2 baseline state).
- Advanced visibility prediction and uncertainty-aware detection regions.
- Additional marker dictionaries and marker sizes.
- Further navigation-uncertainty and calibration-uncertainty propagation refinements beyond the progressive covariance stages in §7.8.

Geometry-dependent PnP measurement covariance is an **established progressive capability** (§7.8), not merely a distant extension.

### 4.3 Out of scope (Established)

The initial module shall **not** implement:

- UAV navigation or flight control.
- Joint UAV and target state estimation.
- General-purpose SLAM, bundle adjustment or loop closure.
- Generic object detection.
- Fleet Orchestrator functionality.
- Mission planning.
- Inter-robot communication.

---

## 5. Preliminary external interface context

### 5.1 UAV Accelerator integration requirements (Preliminary)

| Property | Preliminary requirement | Status |
|---|---|---|
| Middleware | ROS 2 | Established |
| Execution | Onboard UAV companion computer | Established |
| Marker dictionary | OpenCV `DICT_4X4_50` | Established (initial) |
| Marker class | `aruco_4x4_50` | Established (initial) |
| Marker physical size | 1.0 m, configurable | Established |
| Detection action | `DetectObjects` (production name under Auto & Nav) | Open (production) |
| Action goal | Requested object classes | Preliminary |
| Action feedback | Accumulated detections | Preliminary |
| Action result | Final accumulated detections and error information | Preliminary |
| Detection message | `vision_msgs/Detection3DArray` | Candidate |
| Output coordinates | Metric positions in UAV map frame | Established |
| Proposed output convention | ENU relative to `/flight/reference_point` | Candidate |
| Navigation source | External vehicle position and attitude estimates | Established |

The exact production action definition remains under development by the Auto & Nav team.

**Established principle:** Do not freeze an independently invented production action definition in this document. For independent development, a simple provisional ROS 2 action may start and stop processing.

**Established principle:** The ROS 2 action / session interface shall be sufficiently isolated from the core implementation to accommodate subsequent production-interface changes without redesigning the detector or estimator.

### 5.2 Development adapters (Candidate)

VSLAM-drone may provide lightweight adapters that:

- Subscribe to available Webots / payload camera and navigation topics.
- Emulate class-selection and accumulation semantics of the production action.
- Publish diagnostic visualizations compatible with existing Plot2 tooling.

Adapters shall not embed PnP or Kalman-filter mathematics.

---

## 6. Logical architecture

### 6.1 Functional decomposition (Established as logical responsibilities)

```mermaid
flowchart TD
  IMG[Camera images + calibration] --> ALIGN[Sensor interface and temporal alignment]
  NAV[External vehicle navigation] --> ALIGN
  EXT[Camera-to-body extrinsics] --> ALIGN
  ALIGN --> FE[Multi-marker visual front-end]
  FE --> GEO[Geometric localization IPPE Square PnP]
  ALIGN --> GEO
  GEO --> EST[Direct-state pose EKF bank]
  ALIGN --> EST
  SESS[Detection session management] --> FE
  SESS --> EST
  EST --> OUT[Accumulated detections / diagnostics]
  FE --> DIAG[Diagnostics and visualization]
  GEO --> DIAG
  EST --> DIAG
```

These components are logical software responsibilities and do not necessarily correspond to separate ROS 2 nodes or processes.

### 6.2 Sensor interface and temporal alignment

Responsibilities:

- Receive camera images and calibration (intrinsics, distortion model and coefficients).
- Receive external vehicle navigation information.
- Obtain camera-to-body extrinsics.
- Associate each image with the corresponding camera pose at acquisition time.
- Handle coordinate-frame transformations.
- Provide validated inputs to detection and localization.

**Established principle:** Measurement-time processing. All time-dependent quantities used for a measurement shall correspond to the image acquisition time.

Exact navigation message types, synchronization strategy, buffering mechanisms and development adapters: **Open** (subsequent design slices).

### 6.3 Multi-marker visual front-end

Responsibilities:

- Detect all supported ArUco markers visible in an image.
- Extract marker IDs and ordered image corners.
- Associate observations with acquisition timestamps.
- Provide visual detection diagnostics.

**Candidate:** Existing OpenCV ArUco detection as the initial implementation basis.  
**Established (initial baseline):** Full-image detection.  
Predicted visibility shall not restrict discovery of unknown markers (see §8).

Decoded image-corner ordering **shall** be consistent with the marker-local object-point ordering defined in §7.2.

### 6.4 Geometric localization

Responsibilities:

- Estimate the **complete** camera-relative marker pose (translation and rotation) from known marker geometry and detected image corners.
- Validate the geometric solution without imposing a known marker orientation or ground-plane constraint.
- Transform both translation and rotation into the navigation / map frame using the camera pose at image acquisition time.
- Provide map-frame pose measurements and associated uncertainty to the target estimator.
- Retain access to alternative planar pose candidates until geometric and temporal consistency evaluation is completed.

**Established (initial solver baseline):** OpenCV `solvePnPGeneric()` with `SOLVEPNP_IPPE_SQUARE`, subject to numerical validation.

Initial geometric validation shall consider:

- Numerical validity.
- Positive depth of all marker corners.
- Reprojection error under the appropriate camera model (§7.3).
- Projected marker size.
- Consistency of marker identity and corner ordering.

For previously tracked markers, the predicted marker pose and its uncertainty may assist candidate selection and outlier rejection (§7.9).

**Risk (Established awareness):** Self-reinforcing incorrect planar pose initialization — an early wrong IPPE candidate can bias subsequent candidate selection if prediction is trusted too strongly. Initialization and gating policies must mitigate this.

Exact candidate-selection scoring, ambiguity handling, track initialization and acceptance thresholds: **Open**.

### 6.5 Multi-target estimator (direct-state pose EKF bank)

Maintain a bank of **independent direct-state EKFs**, one per marker identity.

The estimator shall support:

- Track initialization from geometric pose measurements.
- State prediction under a nominal static-pose model with configurable process noise.
- Measurement updates from map-frame pose observations.
- Full \(7 \times 7\) state covariance propagation (including position–quaternion cross-covariance).
- Repeated observation consolidation.
- Retention of previously observed markers.
- Access to estimated target pose and uncertainty.

**Established (initial):** Association by decoded marker ID.  
**Assumption (document explicitly):** Physical markers have unique identities within the operational environment. Handling of duplicate physical IDs remains **Open**.

**Superseded baselines (v0.1):** position-only filtering; six-dimensional position–velocity linear KF as the intended estimator. Linear and angular velocities are **deferred extensions**, not part of the v0.2 baseline state.

**Established:** Do **not** introduce a multiplicative error-state estimator as the baseline.

### 6.6 Detection session management

Responsibilities:

- Start and stop detection processing.
- Manage detection session state.
- Apply requested class selection.
- Provide accumulated detection results.
- Handle cancellation and error reporting.

**Established principle:** The session interface shall not contain the geometric localization or target estimation algorithms.

### 6.7 Diagnostics and visualization

Logical provision for:

- Detected marker corners and IDs.
- Raw geometric pose measurements (position and orientation).
- Filtered marker pose estimates.
- Estimated \(7 \times 7\) covariance (or summarized uncertainty).
- Reprojection error.
- Track status and observation counts.
- Predicted marker image positions / corner projections.
- Alternative PnP candidate diagnostics where useful.

Exact ROS 2 diagnostic topics and visualization mechanisms: **Open**.

---

## 7. Mathematical formulation

### 7.1 Coordinate frames (Established notation)

| Symbol | Frame |
|---|---|
| \(M\) | Navigation / map frame (production candidate: ENU) |
| \(B\) | Vehicle body frame |
| \(C\) | Camera optical frame |
| \(A_i\) | Frame of marker with identity \(i\) (origin at geometric centre) |

Rigid transforms use explicit source→destination notation. \(T_{XY}\) maps coordinates expressed in \(Y\) into \(X\):

\[
{}^{X}p = R_{XY}\,{}^{Y}p + p_{XY}
\]

Camera pose from external vehicle pose and extrinsics:

\[
T_{MC}(t) = T_{MB}(t)\, T_{BC}(t)
\]

Map-frame marker centre position from camera-relative translation \(p_{CA}\):

\[
p_{MA} = p_{MB} + R_{MB}\bigl(p_{BC} + R_{BC}\, p_{CA}\bigr)
\]

Map-frame marker orientation:

\[
R_{MA} = R_{MB}\, R_{BC}\, R_{CA}
\]

equivalently via the corresponding unit quaternion composition. All quantities above are evaluated at the **image acquisition time** \(t\).

**Established caution:**

- Proposed production output is ENU.
- PX4 navigation inputs may use NED and FRD conventions.
- Do **not** assume that the PX4 local origin and the UAV map origin (`/flight/reference_point` or equivalent) are identical.
- Adapter layers own convention conversion; the mathematical core shall use one consistent internal convention once selected.

### 7.2 Marker geometry and assumptions (Established)

- Marker physical dimensions are known and configurable.
- Marker orientation is **unknown a priori**.
- Markers may have **arbitrary** spatial orientations.
- **No** horizontal-marker, ground-plane or terrain-height assumption shall be imposed.
- Marker orientation shall be estimated from visual observations.
- Initial operational assumption: marker poses are **static**, but the estimator may accommodate small pose changes through configurable process noise (§7.5–§7.6).

Define the marker-local frame \(A\) at the **geometric centre** of the square. The positive marker \(Z\) axis points **out of the marker face**.

For marker side length \(L\) (outer marker boundary, **excluding** any surrounding white margin), use the ordered object points required by OpenCV IPPE Square:

| Corner | Object point in \(A\) |
|---|---|
| \(P_0\) | \((-L/2,\; +L/2,\; 0)\) |
| \(P_1\) | \((+L/2,\; +L/2,\; 0)\) |
| \(P_2\) | \((+L/2,\; -L/2,\; 0)\) |
| \(P_3\) | \((-L/2,\; -L/2,\; 0)\) |

**Established requirement:** Decoded image-corner ordering shall be consistent with this object-point ordering.

### 7.3 Camera calibration and distortion (Established)

- Input images are **not** required to be rectified.
- Valid camera calibration information is assumed available and **must** correspond to the actual processed image coordinates.
- Camera intrinsics, distortion coefficients and distortion-model information shall be available to the geometric localization component.
- Full-image rectification shall **not** be mandatory.

**Initial baseline:** Detect markers directly in the input image and account for lens distortion during geometric localization.

For conventional OpenCV-compatible **pinhole** radial/tangential distortion models, pass the appropriate camera matrix and distortion coefficients to the PnP and reprojection functions.

Rectified images shall use the corresponding rectified intrinsics and **zero** distortion.

**Established:** Prevent double application of distortion compensation.

**Established (initial supported model family):** Conventional pinhole radial/tangential distortion.

Model-specific corner undistortion or full-image rectification may be introduced later for other distortion models or when required by detection performance.

**Established:** Unsupported distortion models shall **not** be silently interpreted as conventional pinhole distortion.

Exact extrinsic / calibration message and parameter representation beyond these principles: **Open** (remainder of D5).

### 7.4 Geometric pose estimation (Established approach; open thresholds)

A calibrated perspective camera relates known metric marker corners \(\{{}^{A}P_k\}\) to detected image coordinates \(\{u_k\}\).

**Established:** OpenCV PnP as the initial geometric localization approach.  
**Established (initial solver baseline):** `solvePnPGeneric()` with `SOLVEPNP_IPPE_SQUARE`, subject to numerical validation.

The geometric front-end estimates the complete camera-relative marker pose \((p_{CA}, R_{CA})\) and transforms both into the map frame \((p_{MA}, R_{MA})\) (or equivalent quaternion \(q_{MA}\)).

Retain alternative planar pose candidates until geometric and temporal consistency evaluation is completed. Predicted pose and uncertainty from an existing track may assist selection (§7.9), subject to the self-reinforcing-initialization risk noted in §6.4.

Do **not** impose a known marker orientation or ground-plane constraint.

Exact candidate scoring, ambiguity handling and acceptance thresholds: **Open**.

### 7.5 Direct-state EKF — state representation (Established)

One independent EKF per marker identity. Seven-dimensional **direct state**:

\[
x = \begin{bmatrix} p \\ q \end{bmatrix} \in \mathbb{R}^{7}
\]

where:

- \(p \in \mathbb{R}^{3}\) is the marker centre position in frame \(M\);
- \(q = [q_w,\; q_x,\; q_y,\; q_z]^\top\) is a **scalar-first** unit quaternion representing marker orientation in frame \(M\).

Maintain a full \(7 \times 7\) state covariance \(P\), including position–quaternion cross-covariance.

**Established:** Direct-state formulation. A multiplicative **error-state** estimator is **not** the baseline.

Linear and angular velocities are **deferred extensions**.

**Superseded (v0.1):**

- Three-dimensional position-only filtering as the intended baseline.
- Six-dimensional position–velocity filtering as the intended baseline.
- Linear KF as the selected complete estimator.
- “Orientation filtering not required initially.”

### 7.6 Nominal process model and process noise (Established structure; open defaults)

**Nominal static pose model:**

\[
p(k+1) = p(k), \qquad q(k+1) = q(k), \qquad F = I_7
\]

Introduce configurable position and angular **random-walk** process noise. Small nonzero process noise may accommodate imperfect static-target assumptions and slowly changing marker poses.

This model does **not** predict directional target motion during periods without observations.

Represent orientation process noise through physically meaningful **three-dimensional** angular perturbations rather than four independent quaternion noise components. For a **right-multiplicative** angular perturbation \(w_\theta \in \mathbb{R}^{3}\):

\[
q(k+1) = q(k) \otimes \operatorname{Exp}_q(w_\theta)
\]

First-order quaternion noise mapping for scalar-first quaternions:

\[
G_q(q) = \tfrac{1}{2}
\begin{bmatrix}
-q_v^\top \\
q_w I_3 + [q_v]_\times
\end{bmatrix}
\in \mathbb{R}^{4 \times 3}
\]

where \(q_v = [q_x,\; q_y,\; q_z]^\top\) and \([\,\cdot\,]_\times\) denotes the skew-symmetric matrix.

Combined noise mapping:

\[
G(q) = \operatorname{blockdiag}\bigl(I_3,\; G_q(q)\bigr) \in \mathbb{R}^{7 \times 6}
\]

For configurable continuous-time intensities \(s_p\) (position, \(\mathrm{m}^{2}/\mathrm{s}\)) and \(s_\theta\) (angular, \(\mathrm{rad}^{2}/\mathrm{s}\)), initial discrete covariance model:

\[
Q(\Delta t) = \Delta t\, G(q)\, \operatorname{blockdiag}(s_p I_3,\; s_\theta I_3)\, G(q)^\top
\]

Covariance prediction:

\[
P^{-} = P^{+} + Q(\Delta t)
\]

**Units / convention:** \(w_\theta\) is a right-multiplicative angular perturbation in radians; \(s_p\) and \(s_\theta\) are continuous-time spectral densities along the six-dimensional process-noise input. Use of a three-dimensional angular noise input does **not** change the direct-state nature of the estimator.

Default numerical noise intensities: **Open**.

### 7.7 Measurement update and quaternion consistency (Candidate formulation; open exact update)

The geometric front-end provides full map-frame marker pose measurements.

**Candidate** direct position–quaternion measurement representation:

\[
z = \begin{bmatrix} p_{\mathrm{meas}} \\ q_{\mathrm{meas}} \end{bmatrix}, \qquad
h(x) = x, \qquad
H = I_7
\]

Before constructing a quaternion-component innovation, enforce **sign consistency** between the measurement quaternion and the predicted state quaternion. If the measurement quaternion sign is flipped, transform the corresponding measurement covariance consistently, including position–quaternion cross-covariance.

The direct-state EKF shall apply **additive** state corrections. After correction, **normalize** the quaternion. Transform the covariance consistently using the quaternion normalization Jacobian:

\[
J_n(q) = \frac{I_4 - \hat{q}\hat{q}^\top}{\lVert q \rVert}, \qquad
\hat{q} = \frac{q}{\lVert q \rVert}
\]

Full-state normalization Jacobian and update:

\[
J_N = \operatorname{blockdiag}(I_3,\; J_n), \qquad
P_{\mathrm{normalized}} = J_N\, P\, J_N^\top
\]

**Preferred numerical formulation:** Joseph covariance update.

**Established recognition:**

- A unit quaternion has three independent degrees of freedom.
- A normalized quaternion covariance is rank-deficient in its radial direction.
- The seven-dimensional state covariance may therefore be **positive semidefinite** rather than positive definite.
- A naive inversion of a potentially singular innovation covariance is **not** acceptable.

**Exact measurement update formulation: Open.** Admissible approaches include:

- a rank-aware direct quaternion-component update; or
- a locally projected six-dimensional measurement residual;

while retaining the seven-dimensional **direct** state and covariance.

Do **not** silently adopt an error-state formulation.

Position-only measurement updates remain an **admissible future fallback** when justified (§7.9).

### 7.8 Geometric measurement covariance (Established progressive capabilities)

Establish support for per-observation, geometry-dependent PnP measurement covariance.

For four image corners and a six-dimensional local PnP pose parameterization, local covariance approximation:

\[
\Sigma_{\mathrm{PnP}} \approx \bigl(J^\top \Sigma_u^{-1} J\bigr)^{-1}
\]

where \(J\) is the \(8 \times 6\) image-projection Jacobian w.r.t. the pose parameters and \(\Sigma_u\) is the image-corner measurement covariance.

An initial configurable independent corner-noise model may use \(\Sigma_u = \sigma_u^{2} I_8\).

OpenCV `projectPoints()` may provide the required projection Jacobian.

Account explicitly for:

- OpenCV rotation and translation parameter ordering.
- Rotation parameterization.
- Position–orientation cross-covariance.
- Numerical conditioning.
- Planar pose ambiguity.
- Transformation into the navigation frame.
- Conversion into the selected EKF measurement representation.

**Progressive measurement covariance capabilities (Established stages):**

1. Constant configurable covariance for debugging and baseline comparisons.
2. Geometry-dependent covariance from the PnP projection Jacobian.
3. Geometry-dependent covariance augmented by external navigation and extrinsic uncertainty.

The local PnP covariance approximation does **not** represent the full multimodal uncertainty associated with alternative planar pose solutions.

Exact regularization, covariance floors and navigation-uncertainty propagation details: **Open**.

**Established interpretation caution:** Independent target filters are **conditional on the external navigation solution**. Shared navigation errors can correlate different target estimates and successive measurements. Filter covariance shall **not** automatically be interpreted as a fully consistent global target-pose uncertainty.

### 7.9 Pose-based measurement validation (Established intent; open policy)

The filtered marker orientation is intended to support:

- PnP candidate disambiguation.
- Temporal pose consistency.
- Outlier rejection.
- Marker geometry prediction during revisits.

Use **uncertainty-aware** pose consistency rather than assuming a known physical orientation.

The measurement acceptance policy shall account for both position and orientation uncertainty.

An unreliable orientation estimate shall **not** automatically imply that the position measurement is unusable.

Position-only measurement updates are an admissible future fallback when justified.

Exact innovation representation, statistical gating, candidate ranking and fallback policy: **Open**.

---

## 8. Marker prediction and revisits

### 8.1 Capability based on full estimated pose (Candidate / progressive)

Given the estimated marker **pose** \((p, q)\) and the current camera pose, transform all four marker corners into the camera frame and project them into the image.

The full pose covariance may subsequently be propagated through the projection model to estimate image-space corner uncertainty.

Potential applications:

- Expected visibility prediction.
- Revisit detection / reacquisition of known markers.
- Geometric consistency checks.
- Detection prioritization.
- Detection of marker displacement.
- Assistance to PnP candidate selection for tracked markers.

### 8.2 Initial policy (Established)

- Initial visibility prediction should be **diagnostic** rather than restricting the visual front end.
- Full-image detection shall remain available to discover previously unknown markers.
- Predicted visibility shall **not** be treated as an actual visual observation.
- Prediction alone shall not modify the last actual observation timestamp (§9).
- Advanced ROI-based detection remains **deferred**.

---

## 9. Track and session lifecycle

### 9.1 Conceptual distinctions (Established)

| Concept | Meaning |
|---|---|
| Visual marker observation | Decoded ID + ordered image corners at an acquisition stamp |
| Geometric pose measurement | Validated map-frame (or camera-frame) pose from PnP + transforms, with associated covariance |
| Maintained marker track | Persistent 7-D direct-state EKF associated with a marker identity |
| Predicted target state | Time-propagated pose without a new measurement |
| Reported detection | Session-facing output (e.g. `Detection3D`) derived from tracks / measurements |

### 9.2 Per-track information (Candidate)

Consider retaining:

- Marker dictionary and ID.
- State \(x = [p^\top,\; q^\top]^\top\) and covariance \(P \in \mathbb{R}^{7 \times 7}\).
- First observation timestamp.
- Last observation timestamp.
- Last state prediction timestamp.
- Observation count.
- Geometric quality information (e.g. reprojection error, selected PnP candidate index).
- Track status.
- Marker orientation (part of state; not optional metadata only).

### 9.3 Retention policy (Established for static markers)

Static marker estimates should remain available throughout the detection session, even when markers are no longer visible.

### 9.4 Open lifecycle decisions

- Track confirmation criteria.
- Outlier rejection / innovation gating (position and orientation).
- Dynamic target expiration.
- Reinitialization after prolonged absence or geometry failure (including recovery from incorrect planar pose initialization).
- Session reset policy.
- Persistence across separate detection sessions.
- Handling of repeated physical marker IDs.
- When to fall back to position-only updates.

---

## 10. Software design principles (Established)

- Independent ROS 2 package.
- C++ implementation following existing VSLAM-drone conventions.
- Minimal external dependencies.
- OpenCV for visual detection and PnP (`solvePnPGeneric` / `projectPoints` as applicable).
- Separation of ROS integration from core estimation functionality.
- Explicit coordinate and timestamp conventions.
- Configurable sensor interfaces and marker geometry (side length \(L\), dictionary, process-noise intensities).
- Support for multiple simultaneous marker observations.
- Small and independently testable estimation components.
- No unnecessary dependency on simulator-specific APIs.
- No unnecessary dependency on autopilot-specific APIs within the mathematical core.

Detailed class hierarchy, file structure and package name: **Open** (deferred to scaffolding slice).

---

## 11. Preliminary development roadmap

Provisional stages (not authorization to begin implementation):

1. Technical design consolidation (v0.1 architecture; **v0.2 geometric / EKF math**).
2. Independent package scaffolding.
3. Multi-marker visual detection (distortion-aware, full-image).
4. Camera-relative IPPE Square PnP localization with candidate retention.
5. Navigation integration and temporal alignment.
6. Map-frame marker pose localization.
7. Direct-state pose EKF bank and track management.
8. ROS 2 action integration (provisional, then production-aligned).
9. Independent simulation validation in VSLAM-drone.
10. Production integration into UAV Accelerator.

Subsequent extensions (prioritized later): navigation-augmented covariance stage 3, advanced visibility / ROI detection, explicit velocity states and dynamic-target validation.

---

## 12. Open design decision register

| ID | Decision | Status |
|---|---|---|
| D1 | Exact production ROS 2 action definition | Open |
| D2 | Exact production output frame identifier | Open (candidate: ENU @ `/flight/reference_point`) |
| D3 | Navigation input messages and adaptation strategy | Open |
| D4 | Image and pose synchronization / buffering | Open |
| D5 | Camera calibration and extrinsic representation | **Partially resolved** — pinhole distortion family, no mandatory rectification, no silent unsupported models (**Established**); exact message / parameter layout still **Open** |
| D6 | PnP solver selection and ambiguity handling | **Partially resolved** — `solvePnPGeneric` + `SOLVEPNP_IPPE_SQUARE` initial baseline (**Established**, subject to numerical validation); candidate scoring, thresholds and ambiguity policy still **Open** |
| D7 | Filter state representation | **Resolved (baseline)** — 7-D direct state \([p^\top,\; q^\top]^\top\); velocities deferred; error-state not baseline. Static nominal process with configurable RW noise (**Established**) |
| D8 | Process noise formulation | **Partially resolved** — \(Q(\Delta t)=\Delta t\, G(q)\operatorname{blockdiag}(s_p I_3, s_\theta I_3)G(q)^\top\) with right-multiplicative angular noise (**Established** structure); default \(s_p\), \(s_\theta\) still **Open** |
| D9 | Measurement covariance formulation | **Partially resolved** — progressive stages 1–3 and local \(\Sigma_{\mathrm{PnP}}\approx(J^\top\Sigma_u^{-1}J)^{-1}\) (**Established**); regularization, floors and nav-uncertainty details still **Open** |
| D10 | Track initialization and confirmation | Open (incl. planar-pose self-reinforcement risk) |
| D11 | Innovation gating and outlier rejection | Open (pose-aware; position-only fallback admissible) |
| D12 | Session and track persistence | Open |
| D13 | Detection reporting and confidence semantics | Open |
| D14 | Visibility prediction strategy beyond diagnostics | Open |
| D15 | Quantitative validation criteria | Open |
| D16 | Package name and source layout | Open |
| D17 | Exact EKF measurement update (rank-aware 7-D vs projected 6-D residual) | Open — must remain direct-state; Joseph preferred |
| D18 | Quaternion sign convention and covariance transform on flip | Open (sign consistency required; exact transform details TBD) |

---

## 13. Decision summary

### Established design principles

- Independent module; no LocalSLAM / GlobalSLAM / NAM estimator dependency.
- UAV pose is external; no joint UAV–target estimation.
- Measurement-time processing.
- Full-image multi-marker detection as initial baseline.
- Marker-ID association with unique-ID operational assumption.
- Known configurable marker size; unknown a priori orientation; no ground-plane assumption.
- Distortion-aware geometry without mandatory full-image rectification; conventional pinhole model family initially.
- Complete map-frame pose from PnP; orientation estimated and filtered.
- Per-ID **7-D direct-state EKF** \([p^\top,\; q^\top]^\top\) with full \(P\); nominal static pose + configurable RW process noise via \(G(q)\).
- Session / action interface isolated from detector and estimator core.
- Static tracks retained through the session while out of view.
- Progressive measurement covariance; covariance conditional on external navigation.
- Diagnostic-first visibility prediction from full pose; predictions are not observations.
- Transferable ROS-independent core between VSLAM-drone and UAV Accelerator.

### Accepted geometric design decisions (v0.2)

- IPPE Square object points \(P_0\ldots P_3\) at centre frame; \(+Z\) out of face; \(L\) = outer boundary excluding white margin.
- Corner-order consistency required.
- `solvePnPGeneric` + `SOLVEPNP_IPPE_SQUARE` initial solver baseline.
- Distortion handled in PnP/reprojection; no silent unsupported models; no double undistortion.

### Accepted direct-state EKF formulation (v0.2)

- State \(x=[p^\top,q^\top]^\top\), scalar-first unit quaternion, \(P\in\mathbb{R}^{7\times7}\).
- \(F=I_7\); \(Q(\Delta t)=\Delta t\, G(q)\operatorname{blockdiag}(s_p I_3,s_\theta I_3)G(q)^\top\); right-multiplicative angular noise.
- Additive corrections; post-update quaternion normalization with \(J_N\); Joseph form preferred.
- Rank / PSD awareness for quaternion covariance; no naive singular \(S^{-1}\).

### Superseded estimator alternatives

- Position-only baseline filter.
- 6-D position–velocity linear KF as the intended complete estimator.
- Orientation filtering deferred / unnecessary.
- Position-only PnP consumption as the sole estimator input.
- Multiplicative error-state EKF as baseline.

### Remaining mathematical and integration decisions

See §12. Priority: D17–D18 and D10–D11 (update / gating / init), D8–D9 defaults and regularization, D3–D4 navigation sync, D1–D2 production contracts.

---

## 14. Recommended next design discussion

1. Select the exact direct-state measurement update (rank-aware 7-D vs projected 6-D residual), Joseph implementation details and quaternion sign/covariance handling (D17–D18).
2. Define geometric acceptance gates, candidate ranking and initialization safeguards against planar-pose self-reinforcement (D6 remainder, D10–D11).
3. Propose default \(s_p\), \(s_\theta\), \(\sigma_u\) and covariance floors for simulation validation (D8–D9).
4. Continue parallel discussion of provisional development action / nav adapters (D1–D4) without blocking the math slice above.
5. Authorize package scaffolding only after the measurement-update approach is chosen.

---

## Appendix A — Version history

| Version | Date | Summary |
|---|---|---|
| 0.1 | 2026-12-23 | Initial technical design baseline: scope, independent development strategy, UAV Accelerator interface context, logical architecture, preliminary mathematics, software principles, roadmap and open-decision register. Documentation only. |
| 0.2 | 2026-12-23 | Geometric measurement consolidation: marker centre frame and IPPE Square object points; distortion-aware PnP without mandatory rectification; `solvePnPGeneric` + `SOLVEPNP_IPPE_SQUARE` baseline; full map-frame pose measurements. Direct-state 7-D EKF bank \([p^\top,q^\top]^\top\) with static nominal model, right-multiplicative angular process noise via \(G(q)\), progressive geometry-dependent \(\Sigma_{\mathrm{PnP}}\), Joseph / normalization notes. Supersedes position-only and 6-D position–velocity linear KF baselines. Partial resolution of D5–D9; D17–D18 added. |

This document shall evolve alongside implementation and validation while preserving independence from LocalSLAM, GlobalSLAM and NAM estimator execution.
