# VMT-DESIGN-001 — Visual Marker Tracking

**Project:** VSLAM-drone (EKF-MonoSLAM-Range-To-Base)  
**Related architecture:** ADR-ATP-001 — Modular Aerial Target Perception Architecture  
**Intended production environment:** UAV Accelerator  
**Module:** Visual Marker Tracking (VMT)  
**ROS 2 package:** `vmt` (`src/vmt/`)  
**Version:** 3.3  
**Date:** 2026-12-24  
**Status:** Living technical design — VMT Webots twelve-marker benchmark with Tentative expiration (A8b5a), adaptive corner refinement (A8b5b0a/b), evidence-based confirmation (A8b5b1), A8b5 diagnostics, and RViz refinements; horizontal navigation sensitivity characterized (A8c1); configurable additional position measurement uncertainty (A8c2); minimal ROS 2 processing control action (A7c)

**Document identity:** Formerly **ARUCO-DESIGN-001** (v0.1–v0.2). Renamed to **VMT-DESIGN-001** at v0.3 to reflect the generic Visual Marker Tracking module. Historical **ARUCO-DESIGN** / **ARUCO-DEMO** identifiers remain valid for completed design revisions and investigations.

---

## 1. Purpose and document status

This document establishes the technical design of an independent ROS 2 **Visual Marker Tracking (VMT)** module for detecting, localizing and tracking identifiable visual markers using external vehicle navigation information.

VMT is a **generic** marker-tracking capability. **ArUco** is the **initial supported marker technology** (visual front-end), motivated by the January 2027 Drone–Robodog demonstration of the UAV Accelerator project. The generic module name does **not** expand the initial implementation scope: no additional marker technologies and no generic detector plugin framework are in scope until explicitly authorized.

The architecture shall provide a reusable foundation for marker-based target localization, tracking and revisit prediction.

This document consolidates objectives, interface context, logical architecture, mathematical formulation, software principles, package identity and unresolved decisions.

Unlike an accepted architecture decision record, this document is intentionally evolutionary. Technical decisions may be revised as implementation progresses and experimental evidence becomes available.

Changes should be motivated by demonstrated requirements, identified limitations or measurable improvements rather than speculative complexity.

**Implementation status:** **VMT-IMPL-A1**–**A6c** complete in `vmt_core`. **A7a** sensor ingest, **A7b** Detection3DArray / annotated image / RViz markers, and **A7c** minimal processing-control action (`/vmt/track_markers`, `vmt/action/TrackMarkers`) complete on `vmt_node`. This is a generic VMT control interface, independent of any future UAV Accelerator or `DetectObjects` action contract.

Decision status language used throughout:

| Label | Meaning |
|---|---|
| **Established** | Accepted requirement or design principle for subsequent slices |
| **Candidate** | Preferred approach under consideration; not frozen |
| **Open** | Unresolved; must not be silently treated as decided |
| **Superseded** | Previously considered; no longer the baseline |

---

## 2. Module objectives

VMT shall detect supported visual markers in calibrated monocular imagery, estimate their metric three-dimensional poses and maintain temporally consistent estimates of multiple targets. The initial visual front-end detects **ArUco** markers.

Principal objectives:

- Detect and identify multiple markers in a single image (initial: ArUco).
- Estimate metric camera-relative marker **pose** (position and orientation) from known marker size.
- Express marker poses in a common navigation / map frame using external vehicle pose.
- Maintain independent, temporally smoothed pose estimates per marker identity.
- Retain previously observed static markers when they leave the field of view.
- Expose a ROS 2 action to start and stop processing; report accumulated results on a continuous topic.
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

Do not modify LocalSLAM, GlobalSLAM or NAM design documents or production source as part of VMT development unless a later, explicitly scoped reuse decision requires a shared utility extraction.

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
- Starting and stopping processing through a ROS 2 action.
- Reporting accumulated marker detections.

### 4.2 Extensibility objectives (Candidate / future)

The architecture should accommodate, without requiring January-demo delivery of all items:

- Larger marker pose changes and explicitly dynamic targets.
- Target linear / angular velocity estimation and directional motion prediction (**deferred**; not in the v0.3 baseline state).
- Advanced visibility prediction and uncertainty-aware detection regions.
- Additional marker dictionaries, marker sizes, or non-ArUco marker technologies (**deferred**; generic VMT name does not authorize them yet).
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
| Detection message | `vision_msgs/Detection3DArray` | **Established (dev, v1.5 / A7b)** — production field rules still Open |
| Output coordinates | Metric positions in UAV map frame | Established |
| Proposed output convention | ENU relative to `/flight/reference_point` | Candidate |
| Navigation source | External vehicle position and attitude estimates | Established |

The exact production action definition remains under development by the Auto & Nav team.

**Established principle:** Do not freeze an independently invented production action definition in this document. For independent development, a simple provisional ROS 2 action may start and stop processing.

**Established principle:** The ROS 2 action / session interface shall be sufficiently isolated from the core implementation to accommodate subsequent production-interface changes without redesigning the detector or estimator.

### 5.2 Development adapters (Established — VMT-IMPL-A7a sensor path)

**Established (v1.4 / VMT-IMPL-A7a):** package-local `vmt_node` (`vmt_ros`) consumes the unified payload stack without embedding PnP/EKF mathematics:

| Input | Development topic | Type | Notes |
|---|---|---|---|
| Attitude (orientation-only) | `/payload/imu` | `sensor_msgs/Imu` | AHRS; ignore ω/a; reject `orientation_covariance[0]==-1` |
| Position (split) | `/payload/external_position_xy`, `/payload/navigation_altitude` | `geometry_msgs/PointStamped` | Compose on shared stamp |
| Position (complete XYZ) | configurable | `geometry_msgs/PointStamped` | Preferred generic boundary |
| Image | `/payload/image` | `sensor_msgs/Image` | `mono8` / `bgr8` / `rgb8`→BGR |
| Calibration | `/payload/camera_info` | `sensor_msgs/CameraInfo` | Pinhole/`plumb_bob`; latch static |
| Extrinsics | `/tf_static` | TF | \(T_{BC}\): `payload_camera_optical` → `payload_ahrs` |

Future production attitude topic name: `/slam/attitude` (remap). **Do not** subscribe to `/payload/imu_raw` or `/slam/imu`.

**Verified development map origin:** payload XY is world-ENU AHRS position in `odom`; altitude is absolute ENU \(Z\); both share acquisition stamps (`slam-payload-ros-v1`). Policy `consistent_enu_world` — **no** vertical offset; **do not** latch the first altitude as origin.

**UAV Accelerator remainder (not in A7a):** PX4 `VehicleLocalPosition` complete XYZ (NED→ENU, validity fields, local origin vs `/flight/reference_point`, clock domain). No PX4 dependency in the development node.

**Established (v1.5 / VMT-IMPL-A7b — reporting / diagnostics):**

| Output | Default topic | Type |
|---|---|---|
| Accumulated detections | `/vmt/detections` | `vision_msgs/Detection3DArray` |
| Annotated image | `/vmt/image_tracks` | `sensor_msgs/Image` (bgr8) |
| RViz markers | `/vmt/markers` | `visualization_msgs/MarkerArray` |

- **Accumulated confirmed tracks** reported (not current-frame-only); retained across observation gaps; tentative excluded by default (`detections_include_tentative`).
- **Identity:** `Detection3D.id` = `aruco_4x4_50/<marker_id>` (stable physical identity). **Class:** `hypothesis.class_id` = `aruco_4x4_50` (technology/dictionary — **not** the decoded ID). Production DetectObjects class namespace remains **Open**.
- **Pose:** map ENU metres in configured frame (`odom` for development); ROS XYZW; bbox size \((L,L,0)\) planar (thickness not in EKF).
- **Covariance:** \(P_{\mathrm{ROS}}=J_{\mathrm{ROS}} P_7 J_{\mathrm{ROS}}^\top\) with \(J_{\mathrm{ROS}}=\mathrm{blockdiag}(I_3, 2 R_{MA} E(q)^\top)\); fixed-axis 6×6; conditional on navigation; no radial inflation.
- **Confidence:** placeholder `score=1.0` (confirmed) / `0.5` (tentative if enabled) — **not** calibrated probability.
- **Timestamps:** array header = reporting snapshot (processed image stamp); each `Detection3D.header` = `last_accepted_stamp` (observation freshness). EKF not advanced solely to publish.
- **Diagnostics:** annotated image (observations vs predicted projections); RViz outline/axes/text/1σ position ellipsoid; DELETEALL + empty detections on clock reset.
- Processing control action: **Established (A7c)**; see §6.6.

---

## 6. Logical architecture

### 6.1 Functional decomposition (Established as logical responsibilities)

```mermaid
flowchart TD
  IMG[Camera images + calibration] --> ALIGN[Sensor interface and temporal alignment]
  NAV[External vehicle navigation] --> ALIGN
  EXT[Camera-to-body extrinsics] --> ALIGN
  ALIGN --> FE[Multi-marker visual front-end ArUco initial]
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

**Established (v0.7 / VMT-IMPL-A4a — ROS-independent navigation core):**

- **Internal frames:** map/navigation \(M\) = **ENU**; body \(B\) = **FLU**; camera \(C\) = optical. Quaternion scalar-first Hamilton; \(q_{MB}\) body→map; \(q_{BC}\) camera→body.
- **Timestamp:** `int64` nanoseconds in a common clock domain (ROS header stamp after adapter conversion). Absolute stamps not subtracted in float except via `timestamp_delta_seconds`.
- **Buffers:** separate chronological position and attitude deques; capacity default 256; duplicate stamp replaces; out-of-order inserts; overflow drops oldest; invalid samples rejected. Optional `max_interval_ns` (no extrapolation).
- **Interpolation:** linear position; quaternion **SLERP** with sign alignment and normalization. Position and attitude brackets may differ.
- **Vehicle pose query:** both streams required at image stamp; explicit failure if either missing — **no latest-sample fallback**.
- **Extrinsics:** static `CameraExtrinsics` \(\{p_{BC}, q_{BC}\}\) = \(T_{BC}\). Composition \(T_{MC}=T_{MB}T_{BC}\): \(p_{MC}=p_{MB}+R_{MB}p_{BC}\), \(q_{MC}=q_{MB}\otimes q_{BC}\).
- **Adapter note:** VSLAM-drone development prefers `/payload/*` ENU (payload AHRS as body). LocalSLAM `/EKFslam/odometry` uses a D-flip public axis convention — do not use without conversion. PX4 NED/FRD and `/flight/reference_point` remain production-adapter concerns (D3 remainder).

**Established (v1.4 / VMT-IMPL-A7a — ROS sensor ingest):**

- **Attitude adapter:** orientation-only `sensor_msgs/Imu`; XYZW→scalar-first; body frame configurable (`payload_ahrs`); insert into `AttitudeBuffer`.
- **Position adapter:** complete XYZ `PointStamped` **or** development XY/Z composition (`SplitPositionMatcher`, exact stamp by default); insert into `PositionBuffer`. Vertical offset only under explicit `explicit_vertical_offset` policy.
- **Image / CameraInfo:** `cv_bridge`; reject unsupported encodings/distortion; latch first valid calibration; refuse incompatible calibration changes.
- **Extrinsics:** prefer TF `lookupTransform(body, optical)`; configured slam-default fallback; validate finite \(T_{BC}\).
- **Pending-image queue:** chronological acquisition order; process only when calib + extrinsics + `CameraPoseQuery` succeed; no extrapolation; no latest-pose substitute; configurable capacity / acquisition-time wait; overflow drops oldest; >1 s backward clock jump clears nav/pending/tracks. Callbacks never block waiting for navigation.
- **QoS:** reliable KeepLast(64) to match `slam-payload-ros-v1`.
- **Config / launch:** `src/vmt/config/vmt_dev_params.yaml`, `src/vmt/launch/vmt.launch.py`; `use_sim_time` for Webots. Continuous processing without a ROS action.

PX4 VehicleLocalPosition adapter: deferred (production / A9).

### 6.3 Multi-marker visual front-end

Responsibilities:

- Detect all supported ArUco markers visible in an image.
- Extract marker IDs and ordered image corners.
- Provide visual detection diagnostics (optional overlay; separate from detection).

Acquisition timestamps are owned by the subsequent sensor-integration layer; the visual detector itself has **no** ROS clock dependency.

**Established (VMT-IMPL-A2 — OpenCV 4.6 contrib API):**

- Headers / entry points: `opencv2/aruco.hpp`, `cv::aruco::getPredefinedDictionary()`, `cv::aruco::DetectorParameters`, `cv::aruco::detectMarkers()`.
- Do **not** use OpenCV ≥4.7 mainline `objdetect/aruco_detector.hpp` APIs unavailable on the verified 4.6.0 environment.
- Default dictionary: `DICT_4X4_50` (configurable by OpenCV predefined dictionary id; no plugin framework).
- Full-image detection; no mandatory undistort / rectify / resize; no camera intrinsics or marker size required at this boundary.
- Supported inputs: `CV_8UC1` grayscale; `CV_8UC3` **BGR** (OpenCV convention) converted to gray. Empty or unsupported types fail explicitly (`EmptyImage` / `UnsupportedFormat`) and are distinct from a valid image with zero markers.
- Observation: decoded integer ID + four ordered `float` image corners. Dictionary identity is retained on the detector configuration.
- Corner order: **preserve OpenCV `detectMarkers` order** (clockwise, starting at the corner corresponding to object-point \(P_0\) in §7.2). Do **not** reorder by absolute image position.
- Corner refinement is configurable: adaptive (default, next item), `CORNER_REFINE_SUBPIX` with a fixed 5 px half-window (historical regression control), or none. Other `DetectorParameters` remain OpenCV defaults unless overridden.
- **Adaptive refinement (A8b5b0a; production default since A8b5b0b, not calibrated on hardware):** `ArucoCornerRefine::AdaptiveSubpix` decodes without refinement, then applies `cornerSubPix` per marker with half-window \(w=\mathrm{clamp}(\lfloor 0.40\,e_{\min}/N\rfloor,\,2,\,5)\), where \(e_{\min}\) is the shortest quad edge in pixels and \(N\) the modules per side including the border (from the dictionary). If refinement fails, the marker keeps its decoded corners and is marked `FellBack`; it is never dropped. The fixed 5 px window is biased outward when modules are below about 10 px and the white margin is narrow.
- Multiple observations per image; duplicate decoded IDs are **preserved** (not collapsed). Persistent tracking / unique-ID policy remains deferred to track management.
- Detection does not modify the caller’s input image. Optional drawing uses OpenCV `drawDetectedMarkers` on a separate canvas; rejected candidates may be exposed optionally for diagnostics. No detection confidence score in A2.
- Visual detection is separated from calibration and PnP: corners are in the processed image coordinate system for subsequent geometric localization.

Predicted visibility shall not restrict discovery of unknown markers (see §8).

### 6.4 Geometric localization

Responsibilities:

- Estimate the **complete** camera-relative marker pose (translation and rotation) from known marker geometry and detected image corners.
- Validate the geometric solution without imposing a known marker orientation or ground-plane constraint.
- Transform both translation and rotation into the navigation / map frame using the camera pose at image acquisition time (**implemented**, VMT-IMPL-A4b).
- Provide map-frame pose measurements and associated uncertainty to the target estimator (map-frame measurement ready; EKF consumption deferred to A5\*).
- Retain access to alternative planar pose candidates until geometric and temporal consistency evaluation is completed.

**Established (VMT-IMPL-A3a — camera-relative PnP in `vmt_core`):**

- Solver: `cv::solvePnPGeneric()` + `cv::SOLVEPNP_IPPE_SQUARE` (OpenCV 4.6); `cv::Rodrigues` / `cv::projectPoints` for validation.
- Component: `SquareMarkerPnp` operating on one `MarkerObservation` + `CameraCalibration` + explicit marker side length \(L\) (not hard-coded).
- Native pose: Rodrigues `rvec` + `tvec` with \(p_C = R(rvec)\,p_A + tvec\) (metres when \(L\) is in metres). No quaternion at this boundary.
- Calibration: `CameraCalibration` with \(K\), distortion coefficients, explicit `DistortionModel` (`None`, `PinholeRadTan`; `Fisheye` / `Equidistant` rejected). Accepted pinhole coeff counts: 0, 4, 5, 8, 12, 14. Optional image size. Double precision. No ROS `CameraInfo`.
- Validation per candidate: finite corners; nondegenerate observed quad; finite `rvec`/`tvec`; positive camera-frame depth for all four object corners; finite reprojected corners; explicit RMSE.
- **Reprojection error convention:** per-corner Euclidean RMSE  
  \(\mathrm{RMSE}=\sqrt{\sum_{j=0}^{3}\lVert u_{\mathrm{obs},j}-u_{\mathrm{proj},j}\rVert^{2}/4}\) (pixels). Not assumed identical to OpenCV’s optional solver residual.
- Projected-size diagnostic: mean observed image edge length (pixels). Optional configurable max RMSE / min projected size (disabled by default).
- **Candidate retention:** all OpenCV IPPE solutions retained after independent validation; `preferred_valid_index` = lowest-RMSE **valid** candidate. Preference does **not** discard others. No temporal / track / orientation-prior selection in A3a.
- Multi-marker: independent per-observation localization (`localize_all` convenience); no shared mutable pose state.
- Numerical findings (synthetic): noise-free recovery at ~1e−5 m / ≪0.01°; typically **two** valid planar candidates under frontal/oblique geometries; ~0.5 px corner noise → ~cm translation / ~2° rotation class errors (characterization only).

**Established (v0.8 / VMT-IMPL-A4b — map-frame pose and covariance):**

- Representation `MapMarkerMeasurement`: marker id, acquisition stamp, \(p_{MA}\), scalar-first \(q_{MA}\), optional \(7\times7\) \(R_M\), separate `pose_valid` / `covariance_valid`, originating RMSE / projected size.
- Pose: \(p_{MA}=p_{MC}+R_{MC}t_{CA}\), \(q_{MA}=q_{MC}\otimes q(r_{CA})\) with measurement-time \(T_{MC}\) from A4a (stamp must match; no substitute pose).
- Rodrigues→quaternion: \(q(r)=[\cos(\theta/2);\;\sin(\theta/2)\,r/\theta]\); preserves continuous Rodrigues branch (no forced \(q_w\ge0\)); small-angle series; unit normalize with Jacobian.
- Analytical \(J_{qr}=\partial q/\partial r\in\mathbb{R}^{4\times3}\) with \(a=\sin(\theta/2)/\theta\), \(b=[½\theta\cos(\theta/2)-\sin(\theta/2)]/\theta^3\); limit at \(r=0\): \([0;\;½I_3]\).
- Covariance: \(G=\partial z_M/\partial\xi_C\in\mathbb{R}^{7\times6}\) with \(z_M=[p^\top,q^\top]^\top\), \(\xi_C=[r^\top,t^\top]^\top\); \(G=[0_{3\times3},\;R_{MC};\;L(q_{MC})J_{qr},\;0_{4\times3}]\); \(R_M=G\Sigma_{\mathrm{PnP}}G^\top\) (double; OpenCV `Matx`; no Eigen/Armadillo).
- Quaternion sign: map measurement keeps the continuous branch from \(q_{MC}\otimes q(r)\). Explicit flip uses \(D=\mathrm{blockdiag}(I_3,-I_4)\). **Predicted-state-dependent** sign alignment deferred to EKF update (A5b).
- Validity: invalid \(\Sigma_{\mathrm{PnP}}\) ⇒ pose may remain valid with `covariance_valid=false` (no silent zero \(R_M\)). \(R_M\) expected PSD and rank-deficient along \([0_3;q_{MA}]\); not required PD; no artificial radial quaternion uncertainty.
- **Conditional uncertainty:** camera pose and extrinsics treated as deterministic in this slice. \(R_M\) is local visual pose uncertainty conditional on the supplied navigation solution. Vehicle / extrinsic / timestamp uncertainty: future stage-3 extension.
- Per valid IPPE candidate independently; no candidate selection.

Temporal ambiguity resolution remains **Open** / deferred.

For previously tracked markers, the predicted marker pose and its uncertainty may assist candidate selection and outlier rejection (§7.9).

**Risk (Established awareness):** Self-reinforcing incorrect planar pose initialization — an early wrong IPPE candidate can bias subsequent candidate selection if prediction is trusted too strongly. Initialization and gating policies must mitigate this. Alternative candidates may represent substantially different orientations despite similar reprojection errors.

Temporal candidate-selection scoring, track initialization and gating: **Established (provisional, v1.2 / A6b)** — see §6.5. Operational threshold calibration remains **Open**.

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

**Superseded baselines (v0.1):** position-only filtering; six-dimensional position–velocity linear KF as the intended estimator. Linear and angular velocities are **deferred extensions**, not part of the v0.3 baseline state.

**Established:** Do **not** introduce a multiplicative error-state estimator as the baseline.

**Established (v0.9 / VMT-IMPL-A5a — single-marker mathematical estimator):**

- Component `DirectPoseEkf` with state `DirectPoseState`: map ENU \(p\), scalar-first unit \(q\), full \(7\times7\) \(P\), `int64` ns stamp, `initialized` flag. Ordering \(x=[p^\top,q^\top]^\top\). No marker ID / velocity / track fields in the mathematical state.
- **Initialization:** explicit \(p,q,P,t\); validate finite pose, nondegenerate quaternion, domain timestamp, finite/symmetric/PSD \(P\) (rank-deficient admissible). Normalize \(q\) and apply \(J_N=\mathrm{blockdiag}(I_3,J_q)\) with \(J_q=(I-\hat{q}\hat{q}^\top)/\lVert q\rVert\). Failed init does **not** corrupt a previously valid state; successful re-init replaces. No operational track-init policy.
- **Normalization:** preserves input quaternion branch (no forced \(q_w\ge0\)); explicit sign flip uses \(D=\mathrm{blockdiag}(I_3,-I_4)\).
- **Nominal prediction:** \(p^+=p\), \(q^+=q\), \(F=I_7\); \(P^+=P+Q(\Delta t)\) then optional normalize. Equal stamp → no-op; backward / invalid stamp / pre-init → reject without partial update.
- **Process noise:** `ProcessNoiseConfig` \(\{s_p,s_\theta\}\) finite nonnegative (\(\mathrm{m}^2/\mathrm{s}\), \(\mathrm{rad}^2/\mathrm{s}\)); zero allowed. Provisional test intensities only — **not** calibrated operational defaults.
- **Noise mapping:** right-multiplicative \(G_q(q)=\tfrac12[-\,q_v^\top;\,q_w I+[q_v]_\times]\); \(G=\mathrm{blockdiag}(I_3,G_q)\); \(Q(\Delta t)=\Delta t\,G\,\mathrm{blockdiag}(s_p I_3,s_\theta I_3)\,G^\top\).
- **Measurement correction (v1.0 / VMT-IMPL-A5b):** projected 6-D innovation (below); non-mutating `evaluate`; Joseph `correct`; optional configurable NIS gate (disabled by default).

**Established (v1.1 / VMT-IMPL-A6a — filter bank and basic lifecycle):**

- `MarkerIdentity` = `{dictionary_id, marker_id}`; unique physical identity assumed; no multi-hypothesis association for shared IDs.
- `MarkerTrack` wraps one `DirectPoseEkf` plus lifecycle metadata (Tentative/Confirmed), first/last accepted stamps, last decoded stamp, accepted/rejected counts, geometric quality. Metadata separate from mathematical EKF state.
- `MarkerTrackManager`: `std::map` bank; create/remove/clear; predict / predict_all; evaluate_measurement (non-mutating, stamp-matched); apply_measurement (predict-if-needed then correct).
- **Init:** caller supplies selected valid `MapMarkerMeasurement`; uses `DirectPoseEkf::initialize` without covariance inflation; existing identity → `TrackExists` (no overwrite).
- **Confirmation:** provisional; evidence-based since v3.0 (see the confirmation policy in §13e).
- **Duplicates:** second successful correction at the same acquisition stamp for the same identity → `DuplicateObservation` (no IPPE multi-candidate fusion).
- **Retention:** confirmed tracks not auto-expired when unobserved; prediction does not alter observation history; explicit remove/clear only.
- Image-to-track orchestration: deferred (**A6c**).

**Established (v1.2 / VMT-IMPL-A6b — candidate selection, gating, tentative policy):**

- `PoseCandidateSet`: one decoded observation → mutually exclusive map-frame pose hypotheses (`PoseCandidateItem` with candidate index + `MapMarkerMeasurement`). Never fused as independent measurements; no persistent multi-hypothesis EKF bank.
- `CandidateSelector`: geometric usability classification (pose/covariance/identity/stamp/finite); `AmbiguityDiagnostics` (RMSE spread, position/orientation separation with quaternion sign equivalence, `materially_ambiguous` via provisional thresholds).
- **Unknown-marker init:** lowest usable reprojection RMSE; Tentative track; optional init covariance inflation \(P_0=R+G\operatorname{diag}(s_p I_3,s_\theta I_3)G^\top\) then \(J_N\) normalize when materially ambiguous (distinguishes local \(R\) from inflated \(P_0\); provisional \(s_p,s_\theta\)).
- **Existing-track evaluation:** predict once to acquisition stamp; non-mutating `DirectPoseEkf::evaluate` for all usable candidates against the same predicted state.
- **Ranking modes (configurable):** (1) reprojection RMSE; (2) minimum NIS; (3) innovation likelihood \(\mathrm{score}=\mathrm{NIS}+\log\det(S)\) with eigenvalue-stable \(\log\det\) (local Gaussian consistency, not a full planar-hypothesis posterior). Deterministic ties: lower `candidate_index`, then set index. No arbitrary weighted blends.
- **Gating:** independent of ranking; disabled or configurable NIS threshold (provisional \(\chi^2_6\) 99% = 16.812 for experiments — **not** an operationally calibrated default). At most one admissible candidate selected → at most one EKF correction per visual observation; all-reject retains prediction.
- **Confirmation (v3.0 / A8b5b1):** `ConfirmationPolicy::Evidence`, using evidence from the current hypothesis only: accepts, duration, fit margin and viewpoint change. The same rule applies to ambiguous and unambiguous initializations. The earlier rule (accepted count plus `has_disambiguating_accept`) remains as `LegacyCount` for regression comparison only; `confirmation_accepted_count` and `require_disambiguation_if_init_ambiguous` have no effect under the evidence policy.
- **Tentative recovery (provisional):** after ≥`min_observation_rejects_before_recovery` consecutive observation rejects on a Tentative track, reinitialize via `DirectPoseEkf::initialize` to lowest-RMSE usable candidate that differs materially in pose; start fresh hypothesis evidence with the recovery measurement as its first support (implemented in A8b5b1; before that the accepted count was carried over); preserve lifetime diagnostics and first-observation history; increment `recovery_count`; Confirmed tracks never auto-reinit. Self-reinforcing wrong branch that keeps passing NIS is **not** recovered by this policy (documented limitation).
- **Duplicates:** covers init stamp, recovery stamp, repeated accepted stamp, and alternative IPPE candidates of the same observation. Ambiguous duplicate physical detections sharing an ID → conservative reject (unique-identity assumption).
- Production selection / gating / confirmation / recovery **never** access ground truth.
- Recommended initial operational ranking: **InnovationLikelihood** (default); NIS gate on with provisional 16.812 until field calibration.

**Established (v1.3 / VMT-IMPL-A6c — image-to-track core pipeline):**

- `VmtProcessor` / `VmtProcessorConfig` aggregates detector, marker side length, PnP options, image noise, and track-manager / candidate-selection config. Provisional baseline via `make_provisional_processor_config()` (not field-calibrated).
- `process_frame(image, stamp, calibration, camera_pose)` orchestrates: validate → detect → duplicate-ID pre-scan → PnP → per-candidate covariance → map transform → `PoseCandidateSet` → `process_observation`. Failures for one marker do not block others.
- **Timestamps:** `camera.stamp` must equal image stamp (no latest-pose substitution). Repeated stamp → reject without mutation; out-of-order stamp → reject without rewind. Rejected frames do not partially modify tracks.
- **Prediction policy:** lazy — tracks advance inside `process_observation` / explicit predict; no eager `predict_all` of unobserved tracks per frame. Prediction does not change observation stamps/counts. Confirmed tracks retained across gaps; no auto-expiration.
- **Frame results:** `FrameProcessResult` separates current-frame detections/diagnostics from accumulated tracks exposed via `tracks()`.
- **Revisit projection:** `project_marker_pose` / `project_track` using object points and calibrated `projectPoints`; FOV / behind-camera flags; occlusion not modelled; projections do not restrict detection.
- Diagnostic drawing (`draw_marker_projection`) remains separate from processing.
- ROS subscriptions / measurement-time sync: **Established (A7a)**. Detection reporting / diagnostics: **Established (A7b)**. Minimal processing-control action (`/vmt/track_markers`): **Established (A7c)** — generic start/stop control only, independent of UAV Accelerator / `DetectObjects`.

### 6.6 Processing control (Established — VMT-IMPL-A7c)

- `/vmt/track_markers` (`vmt/action/TrackMarkers`) starts processing when a goal is accepted and stops it on cancellation. It is a generic VMT interface, not the production `DetectObjects` contract.
- States are STOPPED and RUNNING. One goal at a time; further goals are rejected.
- The action carries no detections or class selection; accumulated estimates stay on `/vmt/detections`.
- Stopping keeps the filter bank and clears pending images. A restart uses only images acquired after it.
- A clock reset or shutdown aborts the active goal.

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

**Established (v0.5 / VMT-IMPL-A3a):** Core calibration struct `CameraCalibration` with explicit `DistortionModel`; ROS message mapping remains **Open** (remainder of D5).

### 7.4 Geometric pose estimation (Established approach; open thresholds)

A calibrated perspective camera relates known metric marker corners \(\{{}^{A}P_k\}\) to detected image coordinates \(\{u_k\}\).

**Established:** OpenCV PnP as the initial geometric localization approach.  
**Established (initial solver baseline):** `solvePnPGeneric()` with `SOLVEPNP_IPPE_SQUARE` (**validated**, VMT-IMPL-A3a).

**Established (v0.3 — PnP boundary representation):** OpenCV **Rodrigues rotation vectors** (`rvec`) together with translation vectors (`tvec`) remain the **native geometric measurement representation at the PnP boundary**. Conversion to rotation matrices or quaternions occurs downstream of the PnP solver / `projectPoints` Jacobian path as needed for map-frame transforms and the estimator.

**Established (v0.5):** Camera-relative localization returns all geometrically valid IPPE candidates with explicit RMSE.

**Established (v0.8):** Map-frame measurement \(z_M=[p_{MA}^\top,\;q_{MA}^\top]^\top\) with optional \(R_M=G\Sigma_{\mathrm{PnP}}G^\top\) (§6.4 A4b). Camera-relative Rodrigues remain native at the PnP boundary.

The geometric front-end estimates the complete camera-relative marker pose \((p_{CA}, R_{CA})\) and transforms both into the map frame \((p_{MA}, q_{MA})\).

Retain alternative planar pose candidates until geometric and temporal consistency evaluation is completed. Predicted pose and uncertainty from an existing track may assist selection (§7.9), subject to the self-reinforcing-initialization risk noted in §6.4.

Do **not** impose a known marker orientation or ground-plane constraint.

Temporal candidate scoring, ambiguity handling and acceptance: **Established (provisional, v1.2 / A6b)** — see §6.5. Operational calibration remains **Open**.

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

**Established (v0.9 / VMT-IMPL-A5a):** Process model, \(G(q)\), \(Q(\Delta t)\), timestamp prediction policy and covariance normalization implemented in `DirectPoseEkf`. Zero process noise supported. Calibrated operational default \(s_p\), \(s_\theta\): still **Open**.

### 7.7 Measurement update and quaternion consistency (Established — VMT-IMPL-A5b)

The geometric front-end provides full map-frame marker pose measurements \(z=[p_{\mathrm{meas}}^\top,q_{\mathrm{meas}}^\top]^\top\), \(R\in\mathbb{R}^{7\times7}\). The recursive estimator retains its **seven-dimensional quaternion-based direct state** (§7.5).

**Established (v1.0 / VMT-IMPL-A5b) — projected six-dimensional innovation:**

1. **Preconditions:** estimator initialized; measurement pose + covariance valid; stamp equals predicted state stamp (caller predicts explicitly; no implicit predict). Failed evaluate/correct does not mutate state.
2. **Sign alignment:** if \(q_{\mathrm{meas}}\cdot q_{\mathrm{pred}}<0\), flip \(q_{\mathrm{meas}}\) and apply \(D=\mathrm{blockdiag}(I_3,-I_4)\) to \(R\). No forced \(q_w\ge0\). Caller's measurement object is not modified.
3. **Projection** (held at \(q_{\mathrm{pred}}\)):
   \[
   E(q)=2G_q(q),\quad
   L=\operatorname{blockdiag}\bigl(I_3,\;2E(q_{\mathrm{pred}})^\top\bigr)
   =\operatorname{blockdiag}\bigl(I_3,\;4G_q(q_{\mathrm{pred}})^\top\bigr)\in\mathbb{R}^{6\times7}
   \]
   For unit \(q\): \(E^\top E=I_3\), \(E^\top q=0\). Projected orientation residual magnitude \(=2\sin(\theta/2)\), not exactly \(\theta\).
4. **Innovation:** \(\nu=L(z_{\mathrm{aligned}}-x)\), \(H=L\), \(R_6=L R_{\mathrm{aligned}} L^\top\), \(S=HPH^\top+R_6\).
5. **Numerics:** double precision; OpenCV Cholesky solve of \(S\) with LU fallback; reject if rank\(<6\), condition \(\ge10^{14}\), non-PSD, or solve fails. **No** undocumented diagonal inflation. No Eigen/Armadillo.
6. **Non-mutating `evaluate`:** returns status, \(\nu\), \(S\), \(R_6\), \(H\), \(\mathrm{NIS}=\nu^\top S^{-1}\nu\), position error, geodesic orientation error, projected orientation residual, \(S\) conditioning.
7. **Additive correction:** \(K=PH^\top S^{-1}\) (\(7\times6\)); \(x\leftarrow x+K\nu\); Joseph
   \[
   P\leftarrow(I-KH)P(I-KH)^\top+KR_6K^\top
   \]
   then \(J_N\) quaternion/covariance normalize. Timestamp unchanged.
8. **Optional NIS gate** (`MeasurementGateConfig`): disabled by default; chi-square(6) references 12.592 / 16.812 / 22.458 are statistical only — **not** calibrated operational thresholds. Rejection leaves state unchanged.

**Established recognition:** unit-quaternion rank deficiency; 7-D \(P\) may be PSD not PD; local projection is a **measurement representation**, not an error-state estimator. Large planar-branch orientation discrepancies remain locally approximate; expose geodesic diagnostics; do not require convergence from arbitrary wrong IPPE branches.

Position-only measurement updates remain an **admissible future fallback** when justified (§7.9). Operational gating, candidate ranking and track init: **Open** (A6).

### 7.8 Geometric measurement covariance (Established progressive capabilities)

Establish support for per-observation, geometry-dependent PnP measurement covariance.

For four image corners and a six-dimensional local PnP pose parameterization, local covariance approximation:

\[
\Sigma_{\mathrm{PnP}} \approx \bigl(J^\top \Sigma_u^{-1} J\bigr)^{-1}
\]

where \(J\) is the \(8 \times 6\) image-projection Jacobian w.r.t. the pose parameters and \(\Sigma_u\) is the image-corner measurement covariance.

**Established (v0.6 / VMT-IMPL-A3b):**

- Native pose parameterization \(\xi=[r_x,r_y,r_z,t_x,t_y,t_z]^\top\) (Rodrigues then translation). Full \(6\times 6\) \(\Sigma_{\mathrm{PnP}}\) including cross-covariance. **Not** local angular-perturbation or quaternion coordinates.
- Image noise: \(\Sigma_u=\sigma_u^{2} I_8\) with configurable \(\sigma_u>0\). Provisional synthetic baseline \(\sigma_u=0.5\,\mathrm{px}\). Do **not** estimate \(\sigma_u\) from a single four-corner reprojection residual (only 2 residual DoF after 6 pose parameters).
- Jacobian: OpenCV `projectPoints` \(8\times(10+n_{\mathrm{dist}})\) matrix; first six columns = pose Jacobian \(J\in\mathbb{R}^{8\times 6}\).
- Computation: SVD \(J=U\operatorname{diag}(d)V^\top\) ⇒ \(\Sigma_{\mathrm{PnP}}=\sigma_u^{2} V\operatorname{diag}(1/d_i^{2})V^\top\) (OpenCV `SVD`; no Eigen/Armadillo). Symmetrize numerically. Prefer reporting **rank-deficient / invalid** over truncated pseudoinverse that treats null directions as perfectly known.
- Diagnostics: singular values, numerical rank (relative floor), condition number, `CovarianceStatus`. Invalid inputs → no silent zero covariance.
- Per valid IPPE candidate independently; geometric validity ≠ covariance validity; do not discard alternate branches for smaller covariance.
- Limitations: local first-order; branch-conditional; known \(L\) and calibration assumed; no multimodal / nav / extrinsic / systematic-calib / correlated-corner terms. Small \(\Sigma\) does **not** prove correct planar branch.

**Empirical characterization (synthetic):** finite-difference Jacobian agreement; SVD vs LU\((J^\top J)^{-1}\) match; \(\Sigma\propto\sigma_u^{2}\); Monte Carlo (oracle branch association) depth-variance ratio ~1.06–1.13 at 2 m. Geometric sensitivity (1 m marker, \(f=800\), \(\sigma_u=0.5\,\mathrm{px}\)): frontal \(\sigma_{t_z}\) ~0.011 m @5 m → ~2.8 m @80 m (geometry-only; not ArUco decode range).

**Progressive measurement covariance capabilities (Established stages):**

1. Constant configurable covariance for debugging and baseline comparisons.
2. Geometry-dependent covariance from the PnP projection Jacobian (**implemented**, VMT-IMPL-A3b).
3. Map-frame transform \(R_M=G\Sigma_{\mathrm{PnP}}G^\top\) conditional on deterministic \(T_{MC}\) (**implemented**, VMT-IMPL-A4b).
4. Configurable additional map-frame position uncertainty, \(R_M=G\Sigma_{\mathrm{PnP}}G^\top+\operatorname{diag}(\sigma_{xy}^2,\sigma_{xy}^2,\sigma_z^2,0,0,0,0)\) (**implemented**, VMT-IMPL-A8c2; zero by default; see §13e).
5. Covariance propagated from external navigation and extrinsic uncertainty (**possible future enhancement**, not a current requirement).

Exact operational \(\sigma_u\) defaults, covariance floors/regularization and navigation-uncertainty propagation: **Open** (D9 remainder). A8c1 (§13e) shows that an unmodelled horizontal error of a few centimetres dominates; A8c2 covers it with an operator-set additive term.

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

**Established (v1.2 / VMT-IMPL-A6b):** projected 6-D NIS gating and three ranking modes as in §6.5; position-only fallback still **Open**. Operational NIS threshold calibration and multi-hypothesis banks remain out of scope.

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

### 9.2 Per-track information (Established — VMT-IMPL-A6a / A6b)

`MarkerTrack` retains:

- `MarkerIdentity` (dictionary + decoded ID).
- Independent `DirectPoseEkf` (\(x=[p^\top,q^\top]^\top\), \(P\), estimator stamp).
- Lifecycle: Tentative / Confirmed.
- First / last **accepted** observation timestamps; last **decoded** observation timestamp.
- Accepted and rejected measurement counts; geometrically usable / candidate-evaluation counts.
- Latest reprojection RMSE / projected size.
- Duplicate-correction guard (last successful correction stamp).
- Init ambiguity / disambiguation flags; consecutive observation rejects; recovery count (A6b).

Estimator prediction timestamp remains on `DirectPoseEkf`; prediction alone does **not** update accepted/decoded observation stamps or counts.

Observation accounting: one image observation with two IPPE candidates counts as **one** visual observation (accepted or rejected), not two.

### 9.3 Retention policy (Established for static markers)

Static marker estimates should remain available throughout the detection session, even when markers are no longer visible. **Established (v1.1):** confirmed tracks are not auto-expired by default; removal/reset is explicit. Tracks persist across stop and start of processing (A7c). Persistence across node restarts: **Open**.

### 9.4 Open lifecycle decisions

- Track confirmation thresholds (the form is implemented in v3.0; the values are provisional).
- Outlier rejection / innovation gating (position and orientation).
- Dynamic target expiration.
- Reinitialization after prolonged absence or geometry failure (including recovery from incorrect planar pose initialization).
- Persistence across node restarts.
- Handling of repeated physical marker IDs.
- When to fall back to position-only updates.

---

## 10. Software design principles (Established)

- Independent ROS 2 package **`vmt`** under `src/vmt/` (**Established**, VMT-IMPL-A1).
- Core library **`vmt_core`** (ROS-independent algorithms).
- ROS adapter library **`vmt_ros`** and operational node **`vmt_node`** (**Established**, VMT-IMPL-A7a) — subscriptions, conversions, sync, parameters; algorithms remain in `vmt_core`.
- C++17 implementation following existing VSLAM-drone / NAM-style conventions (headers alongside sources under `src/`, `ament_cmake`, `ament_cmake_gtest`).
- Minimal external dependencies; OpenCV for visual detection and PnP (`solvePnPGeneric` / `projectPoints` as applicable); ROS deps confined to `vmt_ros`.
- Separation of ROS integration from core estimation functionality.
- Explicit coordinate and timestamp conventions.
- Configurable sensor interfaces and marker geometry (side length \(L\), dictionary, process-noise intensities).
- Support for multiple simultaneous marker observations.
- Small and independently testable estimation components.
- No unnecessary dependency on simulator-specific APIs.
- No unnecessary dependency on autopilot-specific APIs within the mathematical core.
- No generic detector plugin framework and no additional marker technologies in the initial implementation sequence.
- Independent of LocalSLAM, GlobalSLAM and NAM estimator execution.

Linear-algebra library choice for the estimator core (Eigen vs Armadillo) remains **Open** until the EKF implementation slices; NAM uses Armadillo, GlobalSLAM uses Eigen3. Do not introduce a new shared software framework.

Detailed class hierarchy beyond package / library identity: deferred to successive **VMT-IMPL-A\*** slices (avoid speculative abstractions).

---

## 11. Incremental implementation roadmap

Provisional implementation sequence (slice granularity may be refined according to actual complexity):

| Slice | Scope |
|---|---|
| **VMT-IMPL-A1** | Independent package scaffolding |
| **VMT-IMPL-A2** | Multi-marker visual detection |
| **VMT-IMPL-A3a** | Camera-relative PnP localization |
| **VMT-IMPL-A3b** | Geometry-dependent PnP covariance |
| **VMT-IMPL-A4a** | Navigation integration and temporal alignment |
| **VMT-IMPL-A4b** | Map-frame pose and covariance transformation |
| **VMT-IMPL-A5a** | Direct-state EKF state and prediction |
| **VMT-IMPL-A5b** | Direct-state EKF measurement correction |
| **VMT-IMPL-A6a** | Multi-marker filter bank and basic track lifecycle |
| **VMT-IMPL-A6b** | Planar ambiguity handling, candidate ranking and operational gating |
| **VMT-IMPL-A6c** | Complete image-to-track pipeline and revisit prediction |
| **VMT-IMPL-A7a** | ROS sensor integration / measurement-time sync (`vmt_node`) |
| **VMT-IMPL-A7b** | Detection reporting and diagnostic visualization (**done**) |
| **VMT-IMPL-A7c** | Minimal ROS 2 processing-control action (`/vmt/track_markers`, `vmt/action/TrackMarkers`) — **Complete (v3.3)**; generic VMT control, independent of UAV Accelerator |
| **VMT-IMPL-A8** | Independent simulation validation |
| **VMT-IMPL-A9** | UAV Accelerator integration |

Design consolidation background: ARUCO-DESIGN-001 v0.1–v0.2; **VMT-DESIGN-001 v0.3**–**v1.1** (through filter bank / basic lifecycle).

Unresolved design decisions shall be consolidated progressively during implementation. Subsequent extensions (prioritized later): navigation-augmented covariance (stage 4), advanced visibility / ROI detection, explicit velocity states, dynamic-target validation, additional marker technologies.

---

## 12. Open design decision register

| ID | Decision | Status |
|---|---|---|
| D1 | Exact production ROS 2 action definition | Open |
| D2 | Exact production output frame identifier | Open (candidate: ENU @ `/flight/reference_point`) |
| D3 | Navigation input messages and adaptation strategy | **Partially resolved (v1.4)** — `/payload/imu` orientation-only + XYZ/`split_xy_z` PointStamped adapters; verified `odom` ENU origin; PX4 VLP adapter still **Open** |
| D4 | Image and pose synchronization / buffering | **Partially resolved (v1.4)** — pending-image queue + measurement-time `CameraPoseQuery`; no extrapolation; restart acquisition boundary (A7c) |
| D5 | Camera calibration and extrinsic representation | **Partially resolved (v1.4)** — CameraInfo→`CameraCalibration`; TF/configured \(T_{BC}\); gimbal / dynamic extrinsics still **Open** |
| D6 | PnP solver selection and ambiguity handling | **Partially resolved (v1.2)** — IPPE Square + retention (v0.5); temporal ranking / gating / tentative recovery implemented (A6b); operational threshold calibration and multi-hypothesis banks still **Open** |
| D7 | Filter state representation | **Resolved (baseline)** — 7-D direct state \([p^\top,\; q^\top]^\top\); velocities deferred; error-state not baseline. Static nominal process with configurable RW noise (**Established**) |
| D8 | Process noise formulation | **Partially resolved (v0.9)** — \(Q(\Delta t)=\Delta t\, G(q)\operatorname{blockdiag}(s_p I_3, s_\theta I_3)G(q)^\top\) implemented in `DirectPoseEkf`; default operational \(s_p\), \(s_\theta\) still **Open** |
| D9 | Measurement covariance formulation | **Partially resolved (v0.8)** — stages 2–3a: \(\Sigma_{\mathrm{PnP}}\) + map-frame \(R_M=G\Sigma G^\top\) conditional on deterministic \(T_{MC}\); additive position uncertainty implemented (v3.2 / A8c2); operational \(\sigma_u\) / floors / full nav–extrinsic propagation still **Open** |
| D10 | Track initialization and confirmation | **Partially resolved (v1.2)** — lowest-RMSE init + optional ambiguous \(P_0\) inflation; confirmation = hypothesis-local evidence (v3.0 / A8b5b1), replacing accepted-count + disambiguation; tentative recovery provisional; field-calibrated defaults still **Open** |
| D11 | Innovation gating and outlier rejection | **Partially resolved (v1.2)** — NIS gate + three ranking modes; provisional \(\chi^2_6\) 99% = 16.812 for experiments; operational calibration still **Open** |
| D12 | Session and track persistence | **Partially resolved (v1.1)** — in-session confirmed retention + explicit remove/clear; kept across stop/start, cleared on clock reset (A7c); persistence across node restarts still **Open** |
| D13 | Detection reporting and confidence semantics | **Partially resolved (v1.5)** — Detection3DArray accumulated confirmed; placeholder score; calibrated confidence / production class still **Open** |
| D14 | Visibility prediction strategy beyond diagnostics | Open |
| D15 | Quantitative validation criteria | Open |
| D16 | Package name and source layout | **Resolved (v0.3 / v1.4)** — package `vmt`; libraries `vmt_core` + `vmt_ros`; executable `vmt_node`; design doc `VMT-DESIGN-001` |
| D31 | ROS sensor integration / pending-image sync | **Resolved (v1.4 / VMT-IMPL-A7a)** — attitude/position/image/CameraInfo/TF adapters; split XY/Z; pending queue; config/launch; continuous processing without action |
| D32 | Detection3D reporting / diagnostic visualization | **Resolved (v1.5 / VMT-IMPL-A7b)** — Detection3DArray; \(P_7{\to}P_6\); annotated image; RViz MarkerArray; reset cleanup; placeholder confidence |
| D17 | Exact EKF measurement update (rank-aware 7-D vs projected 6-D residual) | **Resolved (v1.0 / VMT-IMPL-A5b)** — projected 6-D innovation via \(L=\mathrm{blockdiag}(I_3,2E^\top)\); additive Joseph update; direct 7-D state retained |
| D18 | Quaternion sign convention and covariance transform on flip | **Resolved (v1.0)** — map + EKF predicted-state alignment with \(D=\mathrm{blockdiag}(I_3,-I_4)\); continuous branch; no forced \(q_w\ge0\) |
| D19 | PnP-boundary rotation representation | **Resolved (v0.3)** — OpenCV Rodrigues `rvec`/`tvec` native at PnP boundary; estimator retains 7-D quaternion direct state |
| D20 | Core linear-algebra library (Eigen vs Armadillo) | **Deferred** — A5b uses OpenCV `Matx`/`solve` only; revisit if future numerics require more |
| D21 | Visual detection API / observation / image formats | **Resolved (v0.4 / VMT-IMPL-A2)** — OpenCV 4.6 contrib `detectMarkers`; `MarkerObservation` = id + 4 corners; `CV_8UC1` / `CV_8UC3` BGR; OpenCV corner order preserved; subpixel refine default (adaptive window since v2.9); duplicates preserved; no confidence score |
| D22 | Camera-relative PnP interface / validation / RMSE | **Resolved (v0.5 / VMT-IMPL-A3a)** — `SquareMarkerPnp` + `PoseCandidate` (`rvec`/`tvec`); positive-depth + explicit 4-corner RMSE; optional RMSE/size gates; alternate IPPE candidates retained |
| D23 | Geometry-dependent PnP covariance API | **Resolved (v0.6 / VMT-IMPL-A3b)** — `PnpCovarianceEstimator` / `ImageNoiseModel`; SVD \(\Sigma=\sigma_u^{2}V\operatorname{diag}(1/d_i^{2})V^\top\); diagnostics; no silent zero cov |
| D24 | Navigation core / camera pose at image time | **Resolved (v0.7 / VMT-IMPL-A4a)** — `NavigationStateProvider`, SLERP/linear interp, `CameraExtrinsics`, `CameraPoseQuery` → \(T_{MC}(t)\); ENU/FLU; ns timestamps |
| D25 | Map-frame marker measurement / covariance transform | **Resolved (v0.8 / VMT-IMPL-A4b)** — `MapMarkerMeasurement`, Rodrigues→\(q\), \(J_{qr}\), \(G\), \(R_M=G\Sigma G^\top\); conditional nav; rank-deficient PSD along \([0;q]\) |
| D26 | Direct-state EKF init / prediction | **Resolved (v0.9 / VMT-IMPL-A5a)** — `DirectPoseEkf`: \(x=[p^\top,q^\top]^\top\), \(J_N\) normalize, static \(F=I_7\), \(G(q)\), \(Q(\Delta t)\), timestamp policy |
| D27 | Direct-state EKF measurement correction | **Resolved (v1.0 / VMT-IMPL-A5b)** — `evaluate`/`correct`; projected \(\nu\); Joseph; NIS; optional gate; Cholesky/LU failure policy |
| D28 | Multi-marker filter bank / basic lifecycle | **Resolved (v1.1 / VMT-IMPL-A6a)** — `MarkerIdentity`, `MarkerTrack`, `MarkerTrackManager`; Tentative/Confirmed; duplicate-stamp protection; static retention |
| D29 | Planar candidate selection / gating / tentative recovery | **Resolved (provisional policies, v1.2 / VMT-IMPL-A6b)** — `PoseCandidateSet`, `CandidateSelector`, `process_observation`; ranking modes; NIS gate; recovery; confirmation replaced in v3.0 (see D10); no GT in production path |
| D30 | Image-to-track core processing interface | **Resolved (v1.3 / VMT-IMPL-A6c)** — `VmtProcessor::process_frame`; frame stamp policy; duplicate-ID pre-scan; lazy prediction; `FrameProcessResult`; diagnostic `project_marker_pose` |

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

### Accepted geometric design decisions (v0.2 / v0.3)

- IPPE Square object points \(P_0\ldots P_3\) at centre frame; \(+Z\) out of face; \(L\) = outer boundary excluding white margin.
- Corner-order consistency required.
- `solvePnPGeneric` + `SOLVEPNP_IPPE_SQUARE` initial solver baseline.
- Distortion handled in PnP/reprojection; no silent unsupported models; no double undistortion.
- OpenCV Rodrigues `rvec`/`tvec` native at the PnP boundary (v0.3 / D19); map-frame quaternion conversion implemented in A4b.

### Accepted direct-state EKF formulation (v0.2)

- State \(x=[p^\top,q^\top]^\top\), scalar-first unit quaternion, \(P\in\mathbb{R}^{7\times7}\).
- \(F=I_7\); \(Q(\Delta t)=\Delta t\, G(q)\operatorname{blockdiag}(s_p I_3,s_\theta I_3)G(q)^\top\); right-multiplicative angular noise.
- Additive corrections; post-update quaternion normalization with \(J_N\); Joseph form preferred.
- Rank / PSD awareness for quaternion covariance; no naive singular \(S^{-1}\).
- Exact measurement-correction equations remain **Open** until **VMT-IMPL-A5b** (D17).

### Module and package identity (v0.3)

- Module name: Visual Marker Tracking (VMT); ArUco is the initial visual front-end only.
- ROS 2 package `vmt` at `src/vmt/`; libraries `vmt_core` + `vmt_ros`; executable `vmt_node`.
- Implementation slices: **VMT-IMPL-A\***.

### Accepted visual front-end decisions (v0.4 / VMT-IMPL-A2)

- OpenCV 4.6 contrib ArUco API (`detectMarkers` / `DetectorParameters` / `DICT_4X4_50` default).
- `MarkerObservation`: decoded ID + four ordered image corners; dictionary on detector config.
- Supported images: 8-bit gray and 8-bit BGR; invalid input distinguished from “no markers”.
- OpenCV corner order preserved for IPPE Square compatibility; no image-position reordering.
- Subpixel corner refinement default; configurable (adaptive window is the default since A8b5b0b).
- Duplicate IDs retained at the visual boundary; no tracks / temporal association / confidence.
- Detection separated from calibration, undistortion and PnP.

### Accepted camera-relative PnP decisions (v0.5 / VMT-IMPL-A3a)

- `CameraCalibration` / `DistortionModel`; unsupported models rejected explicitly.
- Marker object points \(P_0\ldots P_3\) implemented; \(L\) supplied per call.
- `PoseCandidate`: `rvec`, `tvec`, explicit RMSE, projected size, validity / reject reason.
- `SquareMarkerPnp` with IPPE Square; all valid candidates retained; lowest-RMSE preference only.
- No map-frame transform, EKF or temporal selection in A3a.

### Accepted PnP covariance decisions (v0.6 / VMT-IMPL-A3b)

- Native \(\xi=[r^\top,t^\top]^\top\) \(6\times 6\) \(\Sigma_{\mathrm{PnP}}\); isotropic \(\Sigma_u=\sigma_u^{2}I_8\).
- SVD-based computation from `projectPoints` pose Jacobian; rank-deficient → invalid (not zero uncertainty).
- Independent per IPPE candidate; geometric vs covariance validity separated.
- Stage-3 nav/extrinsic augmentation, operational \(\sigma_u\), floors: **Open**.

### Accepted navigation / camera-pose decisions (v0.7 / VMT-IMPL-A4a)

- ENU map, FLU body, optical camera; scalar-first \(q_{MB}\), \(q_{BC}\).
- `int64` ns timestamps; linear position + SLERP attitude; no extrapolation / no latest fallback.
- \(T_{MC}=T_{MB}T_{BC}\) via `compose_camera_pose` / `CameraPoseQuery`.

### Accepted map-frame transform decisions (v0.8 / VMT-IMPL-A4b)

- \(z_M=[p_{MA}^\top,q_{MA}^\top]^\top\); \(p_{MA}=p_{MC}+R_{MC}t_{CA}\); \(q_{MA}=q_{MC}\otimes q(r_{CA})\).
- Analytical \(J_{qr}\) and \(G\); \(R_M=G\Sigma_{\mathrm{PnP}}G^\top\); camera pose deterministic this slice.
- Continuous quaternion branch; flip via \(D=\mathrm{blockdiag}(I_3,-I_4)\); no predicted-state alignment yet.
- Pose vs covariance validity separated; \(R_M\) PSD rank-deficient expected; no silent zero uncertainty.
- EKF measurement update / gating: deferred to **A5b**.

### Accepted EKF state / prediction decisions (v0.9 / VMT-IMPL-A5a)

- `DirectPoseEkf` / `DirectPoseState`: ENU \(p\), scalar-first \(q\), \(7\times7\) \(P\), ns stamp.
- Init validates finite/symmetric/PSD (rank-deficient OK); \(J_N\) normalization; failed init preserves prior state.
- Static nominal \(F=I_7\); \(P\leftarrow P+Q\); equal stamp no-op; backward rejected.
- Right-multiplicative \(G_q\); \(Q=\Delta t\,G\,\mathrm{blockdiag}(s_p I,s_\theta I)\,G^\top\); zero noise allowed.
### Accepted EKF measurement correction decisions (v1.0 / VMT-IMPL-A5b)

- Projected 6-D innovation \(L=\mathrm{blockdiag}(I_3,2E^\top)\); \(H=L\); additive \(x+K\nu\); Joseph \(P\); \(J_N\) normalize.
- Predicted-state quaternion sign alignment with \(D\); \(\mathrm{NIS}=\nu^\top S^{-1}\nu\); Cholesky then LU; no silent regularization.
- Optional NIS gate (off by default); chi-square(6) refs only.

### Accepted filter-bank / lifecycle decisions (v1.1 / VMT-IMPL-A6a)

- `MarkerIdentity`, `MarkerTrack`, `MarkerTrackManager`; one EKF per identity.
- Tentative → Confirmed via provisional accepted-count threshold (superseded in v3.0); confirmed retained when unobserved.
- Caller-supplied init measurement; duplicate same-stamp correction rejected.

### Accepted candidate-selection decisions (v1.2 / VMT-IMPL-A6b)

- `PoseCandidateSet` / `CandidateSelector` / `MarkerTrackManager::process_observation`.
- Mutually exclusive IPPE hypotheses; at most one correction per visual observation; no multi-EKF bank; no GT in production selection.
- Ranking: RMSE / min-NIS / \(\mathrm{NIS}+\log\det(S)\); eigenvalue-stable \(\log\det\); default **InnovationLikelihood**.
- NIS gating independent of ranking; provisional experimental threshold 16.812.
- Ambiguous init: lowest RMSE + optional \(G\)-mapped inflation; confirmation requires disambiguation evidence when init ambiguous (superseded in v3.0).
- Tentative recovery on persistent gate rejects + material pose difference; Confirmed protected.
- Self-reinforcing wrong branch that remains NIS-admissible is a documented residual risk (not a multi-hypothesis fix in this slice).

### Accepted image-to-track decisions (v1.3 / VMT-IMPL-A6c)

- `VmtProcessor` composes existing detector / PnP / covariance / map / track components; no algorithm redesign.
- Strict measurement-time camera pose; repeated / out-of-order frames rejected without track mutation.
- Duplicate physical IDs in one frame rejected before any fusion.
- Lazy track prediction; confirmed retention across gaps; no auto-expiration.
- Diagnostic revisit projection only; full-image detection remains baseline.
- ROS sensor integration: **Established** (**A7a**). Detection reporting / diagnostics: **Established** (**A7b**). Processing control action: **Established** (**A7c**).

### Accepted ROS sensor-integration decisions (v1.4 / VMT-IMPL-A7a)

- `vmt_ros` / `vmt_node` separate from `vmt_core`; continuous processing without action.
- Orientation-only Imu attitude; complete XYZ or split XY/Z position; verified `odom` ENU origin.
- CameraInfo latch + TF/configured \(T_{BC}\); pending-image measurement-time sync.
- PX4 VLP deferred.

### Accepted detection-reporting decisions (v1.5 / VMT-IMPL-A7b)

- Accumulated confirmed Detection3DArray; tentative optional; gaps retain confirmed.
- Identity vs class vs placeholder confidence distinguished.
- Analytical \(7\times7\to6\times6\) fixed-axis covariance; observation-freshness stamps.
- Annotated `/vmt/image_tracks` and RViz `/vmt/markers` with reset DELETEALL.

### Superseded estimator alternatives

- Position-only baseline filter.
- 6-D position–velocity linear KF as the intended complete estimator.
- Orientation filtering deferred / unnecessary.
- Position-only PnP consumption as the sole estimator input.
- Multiplicative error-state EKF as baseline.

### Remaining mathematical and integration decisions

See §12. Priority: **A8b2** clean three-lap ideal-nav continuity; then **A8c** nav-noise ablations; D8–D9–D10–D11 operational calibration; D1–D2 production contracts; PX4 adapter (A9).

---

## 13b. Dedicated Webots benchmark environment (Established — VMT-IMPL-A8a1)

Independent of LocalSLAM / GlobalSLAM / NAM. Maintained assets (not experiment evidence):

| Asset | Location |
|---|---|
| World | `src/webot_package/worlds/vmt_benchmark/vmt_oval.wbt` |
| Site metadata | `resource/mission_environments/vmt_benchmark.json` (`registration`: `vmt-benchmark`) |
| Registry key | `vmt_benchmark/vmt_oval.wbt` in `multirotor_site.REGISTERED` |
| Reusable PROTO | `src/webot_package/protos/ArucoMarker.proto` (byte-copied beside the world for `EXTERNPROTO`) |
| Authoritative GT catalog | `worlds/vmt_benchmark/markers_gt.json` |
| Textures | `worlds/vmt_benchmark/textures/aruco_4x4_50_idXX.png` (`DICT_4X4_50`, OpenCV `drawMarker`) |
| Generators | `generate_aruco_textures.py`, `build_vmt_oval_world.py` |

**Environment:** Flat ground top at **Z = 0** (AGL datum); footprint ±80 m E/N; `cruise_z_m = [10, 20]`; pad/touchdown/spawn `(0,0)` / `0.07` / `0.2`; ENU; 8 ms; Mavic2Pro + `<extern>`. Earth/Zaca worlds and envelopes unchanged.

**Marker model:** Plane at local \(z=0\) faces \(+Z\); `planeSize = L(1+2m)` with \(L\) the outer black boundary; white margin in texture only; OpenCV-canonical PNG (`filtering 0`, no UV pre-flip, no `TextureTransform`); PROTO uses classic `Appearance`+`ImageTexture` (not PBR — PBR washed out nadir blacks under the payload Camera). Object points \(P_0\ldots P_3\) as §7.2. World-up supports and backing boards are emitted from the catalog by the world builder (supports do not redefine the printed-face pose).

**Backing board (A8a2b):** Thickness \(d=0.02\,\mathrm{m}\). Board centre is placed at \(p_{\mathrm{marker}}-(d/2+\varepsilon)n\) with \(\varepsilon=0.008\,\mathrm{m}\) along the marker normal (not world \(-Z\)), so the board front face sits at local \(z=-\varepsilon\) and cannot Z-fight the printed Plane. Prior coplanar board fronts caused intermittent Camera blinking.

**Catalog authority:** Marker poses, \(L\), margin, dictionary, quaternions (`wxyz`), rotation matrices and Webots axis-angles live only in `markers_gt.json`. The world file is regenerated from it. Future RViz GT publishers and evaluators shall consume the same catalog. GT never enters VMT estimation inputs.

**Arrangement:** IDs 7, 12, 18, 23, 31, 42; common \(L=1.5\,\mathrm{m}\) (≈40 px black side at 12 m / 640×360; A8a2’s \(L=3.0\,\mathrm{m}\) was compensating for Z-fight flicker). Plane corners stay above \(z=0\); \(R_{WA}=R_{\mathrm{tilt}}R_z(\mathrm{yaw})\) with signed tilt so \(n_z>0\) and normals favor the oval interior.

---

## 13c. Benchmark oval mission and payload overlays (Established — VMT-IMPL-A8a2)

| Asset | Location |
|---|---|
| Oval mission | `docs/fixtures/vmt-benchmark-a8a2/vmt-oval-3lap.mission.json` |
| Camera smoke mission | `docs/fixtures/vmt-benchmark-a8a2/vmt-camera-smoke.mission.json` |
| Guidance profile | `docs/fixtures/vmt-benchmark-a8a2/vmt-tangent-3.profile.json` |
| Ideal nav sensors | `payload_resources/sensors/slam-sensors-vmt-nav-zero.json` |
| Noisy nav sensors | `payload_resources/sensors/slam-sensors-vmt-nav.json` |
| Mount / assembly | `slam-rigid` + existing `slam-default` (nadir; no new assembly) |

**Flight geometry:** Stadium oval via existing `circuit` (line + arc), three continuous laps, cruise 12 m AGL, 3 m/s, \(R=15\,\mathrm{m}\), heading `path_tangent`, configuration `mc-continuous` with tangent yaw-rate feedforward. Entry/exit: `vertical_takeoff` → transit line → `waypoint(stop)` → uninterrupted circuit → `waypoint(stop)` → transit → `vertical_land`. Compiled one-lap length ≈ 174.25 m; three-lap circuit ≈ 522.74 m.

**Camera:** Reuse `slam-default` optical mount — verified \(R_{BC}\) with optical \(+Z\to\) body \(-Z\), \(+X\to\) body \(-Y\), \(+Y\to\) body \(-X\) (XYZW ≈ \([1/\sqrt{2},-1/\sqrt{2},0,0]\)). Dedicated sensors: 640×360, HFOV \(\pi/2\), 32 ms (31.25 Hz), CameraInfo \(f_x=f_y=320\). Ideal nav: \(\sigma_{xy}=\sigma_z=0\); noisy inherits \(\sigma_{xy}=0.5\,\mathrm{m}\), \(\sigma_z=0.05\,\mathrm{m}\), seed 7 (not flown in A8a2).

**Rendered validation:** Payload Camera smoke over IDs 7 (horizontal) and 23 (elevated/inclined) at 10 m AGL decodes correct OpenCV IDs after board-gap fix (A8a2b: 100% decode in approach windows). Texture-file decode remains distinct from rendered decode.

**A8b status:** Ideal-nav oval flown with showcase follower; quantitative metrics recorded; **clock_resets ≫ 0** under realtime → uninterrupted revisit not claimed. Next: clock isolation, then **A8c**.

---

## 13d. Integrated benchmark visualization and launcher (Established — VMT-IMPL-A8a3)

Evaluation/visualization only — no estimator, detector, candidate-selection, or flight-controller changes. GT never enters `vmt_node`.

| Asset | Location |
|---|---|
| VMT benchmark params | `src/vmt/config/vmt_benchmark_params.yaml` (\(L=1.5\,\mathrm{m}\), DICT_4X4_50, cov \(k=2\), ori-unc on) |
| Benchmark launch | `src/vmt/launch/vmt_benchmark.launch.py` |
| RViz config | `src/vmt/config/vmt_benchmark.rviz` (fixed frame `odom`) |
| Catalog helpers | `webot_package/vmt_benchmark_catalog.py` |
| Overlay node | `webot_package/vmt_benchmark_viz.py` |
| Integrated launcher | `launch/stacks/webots_vmt_benchmark.sh` |

**Architecture:** `mission_runner --ros-payload` (Webots + nadir payload + nav) ‖ `vmt_node` (benchmark params) ‖ `vmt_benchmark_viz` ‖ optional `rviz2`. No LocalSLAM / GlobalSLAM / NAM.

**Topics**

| Topic | Role |
|---|---|
| `/vmt_benchmark/ground_truth` | Catalog MarkerArray (green outlines/axes/labels); transient-local + periodic re-latch |
| `/vmt/markers` | Estimated markers (amber/orange), axes, text; production publisher |
| `/vmt_benchmark/estimated_markers` | Routed estimate outline/axes/text for independent RViz enable |
| `/vmt_benchmark/position_covariance` | Routed \(P_{pp}\) ellipsoids (\(a_i=k\sqrt{\lambda_i}\); RViz scale = diameters; \(k=2\)) |
| `/vmt_benchmark/orientation_uncertainty` | Routed first-order directional cones from \(\Sigma_{a_i}=[a_i\times]P_{\theta\theta}[a_i\times]^\top\) |
| `/vmt_benchmark/errors` | Identity-matched \(e_p\), \(\\|e_p\\|\), \(e_\theta=2\arccos(\mathrm{clamp}\|q^\top q\|)\); unmatched flagged |
| `/vmt_benchmark/reference_path` | Compiled mission geometry |
| `/vmt_benchmark/truth_path` | UAV GT from `/payload/truth/aircraft/pose` (republished as `odom`) |
| `/vmt_benchmark/navigation_path` | External nav XY+Z composition (exact-stamp when available) |
| `/vmt/image_tracks` | Annotated camera imagery |

**Uncertainty notes:** \(k=2\) is marginal 2σ axis scaling, **not** a joint 3-D 95% region. Orientation graphics are first-order / anisotropic; display clip \(\pi/4\) is visualization-only. Invalid covariance is not replaced by zero.

**Launcher usage**

```bash
./launch/stacks/webots_vmt_benchmark.sh                  # oval, ideal nav, realtime+render+RViz
./launch/stacks/webots_vmt_benchmark.sh --smoke --no-rviz # camera-smoke bounded validation
./launch/stacks/webots_vmt_benchmark.sh --nav noisy       # σ_xy=0.5, σ_z=0.05
# imperfect navigation: also load the additional measurement uncertainty (not automatic)
./launch/stacks/webots_vmt_benchmark.sh --nav noisy --vmt-overlay src/vmt/config/vmt_noisy_nav_overlay.yaml
```

Ideal nav default: `slam-sensors-vmt-nav-zero`. Noisy: `slam-sensors-vmt-nav`. Artifacts under `artifacts/runtime/`.

**Frame:** Catalog ENU ≡ payload `odom` origin (consistent_enu_world). Marker size mismatch between catalog and VMT params fails explicitly.

---

## 13e. Showcase viewpoint and ideal-nav flight (Established — VMT-IMPL-A8b)

**Webots Viewpoint (showcase only):** native `followType "Tracking Shot"` on `webot_robot`, initial offset ≈ behind 12 m / lateral 5 m / above 8 m (`position -12 5 8.2`), `followSmoothness 0.4`. Translation follow without pitch/roll coupling; **no** native yaw-only mode (Mounted Shot rejected). Overview via `build_vmt_oval_world.py --overview`. Does not affect operational nadir camera, extrinsics, physics, or GT.

**Flight procedure:** `./launch/stacks/webots_vmt_benchmark.sh` (ideal nav default) or `docs/evidence/vmt-impl-a8b/run_full_flight.sh` (record + evaluate). Optional `/vmt/frame_diagnostics` JSON (benchmark params).

**A8b (reset-affected, superseded as continuity baseline):** operator-stopped oval; `clock_resets ≈ 137`; `tracks_peak=1`; useful per-sighting accuracy only.

**A8b1 correction:** Unexpected resets were **not** genuine `/clock` rewinds. A shared sensor watermark compared delayed camera stamps (32 ms lattice) against AHRS-advanced time (8 ms), clearing all tracks. Reset authority is the ROS simulation-clock jump callback; measurement stamps no longer trigger global clears. Delayed previous-epoch leftovers after a real rewind are rejected when ≫ ROS time. Evidence: `docs/evidence/vmt-impl-a8b1/`.

**Verified (A8b2 — clean ideal-nav three-lap, six markers):** mission completed through verified landing; `clock_resets=0`; all six markers confirmed and **coexist** (`tracks_peak=6`); accepted-stamp aggregate position RMSE ≈ **0.041 m**, orientation RMSE ≈ **0.034 rad**; observation accounting consistent. Evidence: `docs/evidence/vmt-impl-a8b2/`.

**Verified (A8b3 — twelve-marker ideal-nav + RViz):** catalog expanded with IDs 3, 9, 15, 25, 35, 47 (original six poses unchanged); ground `baseColor (0.27, 0.29, 0.30)`; full three-lap with RViz enabled; `clock_resets=0`; all twelve catalog IDs detected and coexist; max simultaneous decoded in-frame = 2; original-six accepted pos RMSE ≈ 0.041 m (matches A8b2). Caveats: spurious decode ID 17; marker 31 remained Tentative despite many accepts; marker 3 high reject / poor pose. Evidence: `docs/evidence/vmt-impl-a8b3/`.

**Operational validation policy (Established — A8b3 / A8b5a-VIS):** subsequent VMT Webots **tracking and estimation** operational flights shall use the maintained **twelve-marker oval** (`vmt-oval-3lap.mission.json`, ideal or noisy nav as specified, realtime + render + RViz). Bounded portions of this oval are acceptable for focused smoke. The triangular **camera-smoke** mission is retained for **camera / sensor integration** tests only — not as the canonical VMT tracking validation scenario. Headless `--no-rviz` is reserved for non-visual automation only when explicitly justified.

**RViz benchmark visualization (Established — A8b4):** GT outline width 0.025 m; estimated outline width 0.08 m (`markers_outline_line_width_m`) with unchanged physical square side. Cyan current-UAV graphic on `/vmt_benchmark/uav` from matched-stamp XY/Z + latest AHRS attitude (identity fallback removed; quaternion hemisphere stabilized); optional GT UAV via `--gt-uav` (off by default); body scale 2.5×. Recent nav path `/vmt_benchmark/recent_path` (5 s sim-time). Observation activity `/vmt_benchmark/active_markers` from `/vmt/frame_diagnostics` (green accepted / red rejected / no halo retained), freshness 0.5 s sim acquisition time — distinct from Tentative/Confirmed. Optional association links `/vmt_benchmark/observation_links` from current nav pose (not historical camera rays). Evidence: `docs/evidence/vmt-impl-a8b4/`.

**Diagnosed (A8b5 — no policy change):** ID **3** locks a wrong Confirmed pose after both-IPPE bad init near FOV edge; subsequent good geometry is continuously decoded but NIS-rejected (median NIS≈242; 0 admissible good candidates); Confirmed tracks have no recovery. Ghost ID **17** is a false decode overlapping real ID 15 (irregular larger quad), real Tentative track with indefinite retention — not a viz artifact. ID **31** stays Tentative because `rmse_spread` never exceeds the 1.0 px disambiguation threshold despite 314 accepts and large orientation separation. Enriched read-only `/vmt/frame_diagnostics`. Evidence: `docs/evidence/vmt-impl-a8b5/`.

**Tentative expiration (Established — A8b5a):** `MarkerTrackManager::expire_tentative_tracks(evaluation_stamp)` removes Tentative tracks when `evaluation_stamp − last_accepted_stamp ≥ tentative_max_unsupported_age_s` (benchmark: enabled, **5.0 s** provisional). Confirmed tracks are exempt and remain across observation gaps. Evaluation uses successfully processed **image acquisition stamps** only (including empty-decode frames); runs **before** admitting observations at that stamp; does not predict EKFs. Support stamp refreshes on init / accepted correction / successful tentative recovery only — not on rejects, decode-only notes, prediction, or republish. Expired identities may reinitialize as fresh Tentative tracks. ROS publishes explicit per-identity Marker `DELETE`s then live ADDs; diagnostics expose `expired_tentative_count` / `expired[]` separately from rejects/recovery/init/resets. Core default keeps expiration **disabled** (historical indefinite Tentative retention). ID 31 may expire during long gaps while still Tentative — confirmation addressed in A8b5b. Evidence: `docs/evidence/vmt-impl-a8b5a/`.

**Confirmation investigation (A8b5b0 — offline; policy PROPOSED, NOT IMPLEMENTED):** an exact replay of the recorded twelve-marker oval (5092/5092 observations reproduced; one independent trajectory) shows:

- *Root cause of ID 3 (revises A8b5):* sub-pixel corner refinement (half-window 5 px) pulls corners into the white border. Median ID 3 PnP error is 0.68 m; with a 3 px window in replay only it is 0.08 m. Production still uses 5 px.
- *Current rule:* can confirm after 64 ms and < 1° of parallax. `rmse_spread > 1 px` blocks ID 31 and delays ID 35. **Defect:** tentative recovery keeps `accepted_observation_count`, contrary to the "reset confirmation evidence" text in this document (ID 47 confirmed on 2 post-recovery observations).
- *Proposed rule, per pose hypothesis:* ≥ 3 accepts, ≥ 0.5 s, ≥ 10° viewing angle, and ray-triangulated centre within 1% of range of the estimate; `rmse_spread` no longer required; no stationary-camera exception. All values provisional.
- *Status:* on recorded corners the proposal confirms 9/12 with none wrong, but withholds IDs 3, 12 and 18. With a 2 or 3 px window it confirms 12/12 on the first lap. **NO-GO for A8b5b1 until corner refinement is addressed.**

Evidence: `docs/evidence/vmt-impl-a8b5b0/`.

**Corner refinement corrected (A8b5b0a — benchmark configuration):** with adaptive refinement (§6.3) and unchanged policies, corner RMSE on the recorded oval falls from 1.61 to 0.52 px, and ID 3 median PnP error from 0.68 to 0.08 m. Live oval: 12/12 Confirmed, 4720 accepts / 372 rejects (fixed 5 px: 2319 / 2773). A 2 px fixed window performs equally on this recording; the adaptive rule is supported by synthetic tests at larger marker sizes. **Open:** ID 9 is Confirmed with a 57° orientation error, because one bad corner in its first frame selects the wrong IPPE candidate and the current rule confirms it after 64 ms. \(\sigma_u=0.5\) px is unchanged and slightly conservative for single images; a common 0.2 px inward bias remains. Evidence: `docs/evidence/vmt-impl-a8b5b0a/`.

**ID 9 orientation verified (A8b5b0b):** the 57.0° error is real. Quaternion and rotation-matrix formulas agree, and the EKF, Detection3D, evaluator and RViz geometry agree to 5e-11. It is a face-normal error (in-plane 0.25°) with a 0.045 m centre error: the mirrored IPPE solution. The current rule treats any large RMSE difference between candidates as disambiguation, even when the *worse*-fitting candidate was accepted.

**Confirmation policy (Established — A8b5b1; proposed in A8b5b0b):** all evidence belongs to the current hypothesis and restarts on initialization, reinitialization and recovery. A Tentative track is Confirmed when there are at least 3 accepts, at least 0.5 s between the first and last accept, the fit margin \(m\ge 0\), and either \(m\ge 0.25\) px² or a viewpoint change of at least 10°.

- *Fit margin:* \(m\) is the mean over accepted two-candidate observations of \(\mathrm{clip}(r_{\mathrm{other}}^2-r_{\mathrm{accepted}}^2,\pm 1\ \mathrm{px}^2)\), with \(r\) the reprojection RMSE. An observation without an alternative adds nothing. With no pairs at all, \(m=0\) in the decision, so only viewpoint can satisfy the last condition; diagnostics report `null`, not zero.
- *Viewpoint:* the largest angle at the current marker estimate between the first camera position and later ones (counted every 5 cm). Turning the camera on the spot does not count.
- *Storage:* constant size per track. Lifetime counters are separate and unchanged.
- *Parameters:* `confirmation_policy`, `confirmation_min_accepted`, `confirmation_min_duration_s`, `confirmation_min_fit_margin_px2`, `confirmation_strong_fit_margin_px2`, `confirmation_min_viewpoint_deg`, `confirmation_fit_clip_px2`. Invalid values stop the node.
- *Verified:* identical decisions to the experimental policy on every replay. Live three-lap oval: 12/12 Confirmed in 0.51–0.90 s, final errors at most 0.014 m and 0.82°. ID 9 recovers before it confirms and ends at 0.55° (57.0° under the old rule). False ID 17 is never Confirmed and expires.
- *Limits:* confirmation does not guarantee a correct pose. In synthetic hover 1609 of 2160 trials confirm, one with a wrong orientation and 29 with a range error above 2%; no hover has been flown. IPPE's second solution can be numerically unstable, and a meaningless alternative counts as full support for the accepted pose.

**All thresholds remain provisional pending broader navigation and real-camera validation.** Expiration, recovery triggers and the estimator equations are unchanged. Evidence: `docs/evidence/vmt-impl-a8b5b1/`, `docs/evidence/vmt-impl-a8b5b0b/`.

**Horizontal navigation sensitivity (Verified — A8c1; no estimator change):** independent zero-mean XY noise was added to the navigation position, with ideal altitude and attitude, on the recorded oval (21 noise seeds) and in one live XY-50 oval.

- *Result:* at \(\sigma=0.10\), \(0.25\) and \(0.50\) m per axis the estimator does not build a map. With seed 7 no marker is Confirmed and no track remains at landing; over 21 seeds XY-10 ends with 0.24 of 12 Confirmed on average. The limit lies between 0.02 m (12/12 Confirmed) and 0.05 m (2.9/12).
- *Mechanism:* \(R_M\) contains only PnP uncertainty, so position innovations fail the NIS gate (71–91 % of observations; in at least 99.9 % of failures the position part alone is out of range). Two rejects restart a Tentative track, so hypotheses rarely reach the 0.5 s needed for confirmation, and unconfirmed tracks expire after each pass.
- *Accuracy:* filtered position RMSE equals single-measurement RMSE at these levels (0.20, 0.37, 0.71 m), so there is no averaging benefit. Orientation is almost unaffected.
- *Diagnostic counterfactual:* adding \(\mathrm{diag}(\sigma^2,\sigma^2,0)\) to the position block of the recorded \(S\) lets 98 % of observations pass the unchanged gate. This is not a closed-loop result.
- *Covariance:* reported position covariance is already optimistic with ideal navigation (31 % of errors inside the 95 % ellipsoid; process noise is zero by default), so a navigation term alone will not make it consistent.

Confirmation, recovery, gating and noise parameters are unchanged. Evidence: `docs/evidence/vmt-impl-a8c1/`.

**Additional position measurement uncertainty (Established — A8c2):** `MapPoseTransformer` adds \(\operatorname{diag}(\sigma_{xy}^2,\sigma_{xy}^2,\sigma_z^2)\) to the position block of every candidate's valid visual \(R_M\). Initialization, ranking, gating, correction and recovery use the same \(R_M\). EKF and all policies are unchanged.

- *Parameters:* `additional_position_noise_xy_m` (per axis) and `additional_position_noise_z_m`, standard deviations in metres, finite and ≥ 0. Zero is the core, ROS and ideal-navigation default and reproduces earlier results exactly.
- *Imperfect navigation:* `src/vmt/config/vmt_noisy_nav_overlay.yaml` sets 0.50 / 0.0 and is loaded only on request. Set `xy` to the expected horizontal navigation error per axis and `z` to the expected altitude error. The values are simulation settings, not hardware recommendations.
- *Result with XY-50 noise:* EKF corrections rise from 9.4 % to 98.7 % of observations; 12/12 markers Confirmed and kept with five noise seeds and in the live oval; final errors at most 0.147 m and 0.5° in flight. 0.25 m rejects about 17 %; 0.75 m is no more accurate.
- *Cost:* with ideal navigation the 0.50 m setting raises the median final error from 0.006 to 0.085 m, so accurate navigation should use zero.
- *Confirmation:* policy G does not test position accuracy. Under this noise 6 of 12 markers were 0.17–0.38 m off when first Confirmed.
- *Limitations:* no attitude uncertainty, no compensation of navigation bias, no model of time-correlated error, and no claim of calibrated covariance. The vertical term is unit tested only.

Evidence: `docs/evidence/vmt-impl-a8c2/`.

### Timestamp architecture (Established — A8b1)

| Concept | Role |
|---|---|
| Simulation clock (`/clock`) | Genuine rewind / bag-loop detection via `create_jump_callback` |
| Measurement acquisition stamps | Ordering, nav interpolation, pending eligibility, EKF time |
| Monotonic host time | Wall timers / latency diagnostics only |

### Observation accounting (Established — A8b2)

- **Authoritative accepts:** per-frame `accepted_correction_count` / observation `accepted` flags on `/vmt/frame_diagnostics`.
- **Detection3D:** republishes retained tracks each processed frame; per-detection header stamp is `last_accepted_stamp` (freshness), not a new observation.
- Do not treat Detection3DArray message-header stamps or republish counts as accepted-measurement populations.

---

## 14. Recommended next steps

1. **VMT-IMPL-A8b5b1** — done (v3.0). Remaining from it: a recorded hover, before relying on the stationary branch.
2. **VMT-IMPL-A8b5c–e** (optional) — Confirmed recovery/demotion; init quality gates; soft decode-quad sanity (no GT whitelist).
3. **VMT-IMPL-A8c** — A8c1 (horizontal navigation noise) and A8c2 (additional position uncertainty) done. A7c (processing control action) done, closing milestone [VMT-M1](../milestones/vmt-m1.md). Full navigation covariance propagation, and vertical, attitude, bias or correlated-noise studies, remain optional.
4. Propose operational default \(s_p\), \(s_\theta\), \(\sigma_u\), NIS thresholds and confirmation criteria (D8–D9–D10–D11 remainder).
5. Plan PX4 VehicleLocalPosition / `/flight/reference_point` production adapter without changing `vmt_core`.

---

## Appendix A — Version history

| Version | Date | Summary |
|---|---|---|
| 0.1 | 2026-12-23 | **ARUCO-DESIGN-001** initial technical design baseline: scope, independent development strategy, UAV Accelerator interface context, logical architecture, preliminary mathematics, software principles, roadmap and open-decision register. Documentation only. |
| 0.2 | 2026-12-23 | **ARUCO-DESIGN-001** geometric measurement consolidation: marker centre frame and IPPE Square object points; distortion-aware PnP without mandatory rectification; `solvePnPGeneric` + `SOLVEPNP_IPPE_SQUARE` baseline; full map-frame pose measurements. Direct-state 7-D EKF bank \([p^\top,q^\top]^\top\) with static nominal model, right-multiplicative angular process noise via \(G(q)\), progressive geometry-dependent \(\Sigma_{\mathrm{PnP}}\), Joseph / normalization notes. Supersedes position-only and 6-D position–velocity linear KF baselines. Partial resolution of D5–D9; D17–D18 added. |
| 0.3 | 2026-12-23 | Renamed to **VMT-DESIGN-001** (Visual Marker Tracking). Package identity `vmt` / `vmt_core` / `vmt_node` (D16). Distinguishes generic VMT from initial ArUco visual front-end without expanding scope. Accepts Rodrigues `rvec`/`tvec` as native PnP-boundary representation (D19); estimator retains 7-D quaternion direct state; exact EKF measurement correction remains Open until VMT-IMPL-A5b. Authorizes incremental **VMT-IMPL-A\*** roadmap; scaffolding not blocked on D17. |
| 0.4 | 2026-12-23 | **VMT-IMPL-A2** ArUco visual front-end in `vmt_core`: OpenCV 4.6 contrib `detectMarkers` API; `MarkerObservation` / detector config; `CV_8UC1` and `CV_8UC3` BGR inputs; OpenCV corner order preserved; subpixel refinement default; duplicate IDs preserved; diagnostics separated from detection (D21). No PnP / EKF / ROS. |
| 0.5 | 2026-12-23 | **VMT-IMPL-A3a** camera-relative IPPE Square PnP: `CameraCalibration` / `DistortionModel`; marker object points; `SquareMarkerPnp` + `PoseCandidate` (`rvec`/`tvec`); positive-depth and explicit 4-corner RMSE; alternate candidates retained (D5/D6 partial, D22). No covariance / nav / EKF. |
| 0.6 | 2026-12-23 | **VMT-IMPL-A3b** geometry-dependent \(\Sigma_{\mathrm{PnP}}\): native \(\xi=[r^\top,t^\top]^\top\); \(\Sigma_u=\sigma_u^{2}I_8\); SVD of \(8\times6\) `projectPoints` Jacobian; per-candidate; rank-deficient refused; Monte Carlo / distance sensitivity evidence (D9 partial, D23). No map-frame / nav / EKF. |
| 0.7 | 2026-12-23 | **VMT-IMPL-A4a** navigation core: ENU/FLU conventions; ns timestamps; position/attitude buffers; linear + SLERP interpolation; `CameraExtrinsics` / \(T_{MC}=T_{MB}T_{BC}\); adapter requirements documented (D3/D4 partial, D24). No marker map-frame transform / EKF / ROS node. |
| 0.8 | 2026-12-23 | **VMT-IMPL-A4b** map-frame marker pose/covariance: Rodrigues→\(q\), \(J_{qr}\), \(G\), \(R_M=G\Sigma G^\top\); `MapMarkerMeasurement`; conditional nav uncertainty; quaternion sign/\(D\) flip; expected rank deficiency (D9/D18 partial, D25). No EKF / gating / ROS node. |
| 0.9 | 2026-12-23 | **VMT-IMPL-A5a** direct-state EKF state/prediction: `DirectPoseEkf`; \(J_N\) normalize; static \(F=I_7\); right-multiplicative \(G(q)\); \(Q(\Delta t)\); timestamp policy (D8 partial, D26). No measurement update / gating / track bank / ROS node. |
| 1.0 | 2026-12-23 | **VMT-IMPL-A5b** projected 6-D measurement correction: sign align + \(D\); \(L\)/\(\nu\)/\(S\); Joseph; NIS; optional gate; Cholesky/LU failure policy (D17/D18/D27). No track bank / ROS node. |
| 1.1 | 2026-12-23 | **VMT-IMPL-A6a** multi-marker filter bank: `MarkerIdentity` / `MarkerTrack` / `MarkerTrackManager`; Tentative/Confirmed; duplicate-stamp protection; static retention; roadmap split A6a/A6b/A6c (D10/D12 partial, D28). No candidate ranking / ROS node. |
| 1.2 | 2026-12-23 | **VMT-IMPL-A6b** planar candidate selection: `PoseCandidateSet` / `CandidateSelector` / `process_observation`; ambiguity diagnostics; RMSE/min-NIS/likelihood ranking; NIS gating; ambiguous-init inflation; tentative confirmation/recovery; duplicate protection (D6/D10/D11 partial, D29). No image-to-track / ROS node. |
| 1.3 | 2026-12-23 | **VMT-IMPL-A6c** image-to-track core: `VmtProcessor` / `process_frame`; stamp policy; duplicate-ID pre-scan; lazy prediction; `FrameProcessResult`; diagnostic `project_marker_pose`; confirmation semantics fix (distinguishable RMSE required); D30. No ROS node. |
| 1.4 | 2026-12-23 | **VMT-IMPL-A7a** ROS sensor integration: `vmt_ros` / `vmt_node`; orientation-only Imu; XYZ / split XY/Z; CameraInfo/image; TF \(T_{BC}\); pending-image sync; config/launch; verified `odom` ENU origin; D3/D4/D5 partial, D31. No action / Detection3DArray / PX4. |
| 1.5 | 2026-12-23 | **VMT-IMPL-A7b** Detection3DArray reporting + diagnostics: accumulated confirmed tracks; identity/class/placeholder confidence; \(P_7{\to}P_6\); annotated image; RViz markers; reset cleanup; D13 partial, D32. No action / PX4. |
| 1.6 | 2026-12-23 | **VMT-IMPL-A8a1** dedicated Webots `vmt_oval` environment; site `vmt-benchmark`; reusable `ArucoMarker` PROTO; authoritative `markers_gt.json`; DICT_4X4_50 textures; six static markers. No mission / payload / RViz / VMT algorithm changes. |
| 1.7 | 2026-12-23 | **VMT-IMPL-A8a2** continuous oval mission + `vmt-tangent-3` / `mc-continuous`; `slam-default` nadir confirmed; `slam-sensors-vmt-nav{-zero}`; OpenCV-canonical textures + Appearance PROTO; \(L=3.0\,\mathrm{m}\); rendered Camera decode for IDs 7 and 23. No VMT estimator / RViz / full 3-lap bench. |
| 1.8 | 2026-12-23 | **VMT-IMPL-A8a2b** marker/board Z-fighting confirmed and fixed (board centre \(p-(d/2+\varepsilon)n\), \(\varepsilon=8\,\mathrm{mm}\)); \(L\) returned to \(1.5\,\mathrm{m}\) after size ablation showed 1.0/1.5/3.0 all decode once rendering is stable. |
| 1.9 | 2026-12-23 | **VMT-IMPL-A8a3** RViz benchmark overlays + integrated launcher: `vmt_benchmark_params.yaml`, GT/errors/paths viz node, position+orientation uncertainty graphics (\(k=2\)), `vmt_benchmark.rviz`, `webots_vmt_benchmark.sh`; short smoke (not full 3-lap). |
| 2.0 | 2026-12-23 | **VMT-IMPL-A8b** Tracking-Shot showcase viewpoint; ideal-nav oval flight metrics (all six markers confirmed, ~0.12 m pos RMSE); `clock_resets ≫ 0` under realtime blocks uninterrupted revisit claim; conditional GO for A8c after clock isolation. |
| 2.1 | 2026-12-23 | **VMT-IMPL-A8b1** false resets from sensor watermark vs delayed camera stamps; ROS `/clock` jump callback for genuine resets; bounded smoke `clock_resets=0`, `tracks_peak=2`; GO for A8b2. |
| 2.2 | 2026-12-23 | **VMT-IMPL-A8b2** clean three-lap ideal-nav to landing: `clock_resets=0`, six coexisting confirmed tracks, accepted pos/ori RMSE ≈ 0.041 m / 0.034 rad, consistent observation accounting; GO for A8c. |
| 2.3 | 2026-12-23 | **VMT-IMPL-A8b3** twelve-marker catalog (added 3/9/15/25/35/47; original six poses frozen), darker ground, RViz-required full three-lap ideal-nav; `clock_resets=0`, multi-marker FOV observations; GO for A8c with noted tentative/spurious caveats. |
| 2.4 | 2026-12-23 | **VMT-IMPL-A8b4** RViz refinements: thicker estimated outlines (0.08 m), cyan UAV+heading, 5 s recent path, frame-diagnostics activity halos (0.5 s), observation-link association layer; RViz smoke PASS; GO for A8c. |
| 2.5 | 2026-12-23 | **VMT-IMPL-A8b5** diagnostic investigation: ID 3 Confirmed NIS lock after bad dual-IPPE init; ghost ID 17 false decode near ID 15 + Tentative retention; ID 31 confirmation blocked by unreachable `rmse_spread` threshold; read-only diagnostics enrichment; corrective slices A8b5a–e proposed only. |
| 2.6 | 2026-12-23 | **VMT-IMPL-A8b5a** Tentative unsupported-age expiration (benchmark 5 s provisional; Confirmed exempt); measurement-time evaluation before observation admit; RViz/detection DELETE cleanup; diagnostics `expired[]`. **A8b5a-VIS:** full three-lap oval operational validation (RViz); oval established as canonical tracking scenario; camera-smoke reserved for sensor integration; GO for A8b5b. |
| 2.7 | 2026-12-23 | **VMT-IMPL-A8b5b0** offline confirmation investigation: exact replay, corner-refinement bias identified as ID 3 root cause, retained-count recovery defect recorded, viewpoint + ray-agreement confirmation policy **proposed, not implemented**; NO-GO for A8b5b1 until corner refinement is addressed. |
| 2.8 | 2026-12-23 | **VMT-IMPL-A8b5b0a** adaptive subpixel corner refinement in `ArucoDetector`, enabled in the VMT benchmark configuration; fixed 5 px mode kept as default; ID 3 corrected; ID 9 wrong-orientation confirmation recorded as open; GO for A8b5b0b. |
| 2.9 | 2026-12-23 | **VMT-IMPL-A8b5b0b** adaptive corner refinement promoted to production default (core, ROS, generic config); ID 9 57° orientation error verified; confirmation policy with hypothesis-local fit margin **proposed, not implemented**; GO for A8b5b1. |
| 3.0 | 2026-12-23 | **VMT-IMPL-A8b5b1** evidence-based confirmation implemented as the default: hypothesis-local accepts, duration, fit margin and viewpoint; recovery starts fresh evidence; old rule kept as `LegacyCount`. Exact parity with the experimental policy; full three-lap oval with RViz: 12/12 Confirmed and ID 9 corrected. All thresholds provisional pending broader navigation and real-camera validation. GO for A8c (noisy navigation). |
| 3.1 | 2026-12-24 | **VMT-IMPL-A8c1** horizontal navigation noise characterized (replay with 21 seeds, live XY-50 oval with RViz): no usable map at 0.10 m per axis or above; cause traced to the missing navigation term in the measurement covariance. No estimator change. Navigation covariance propagation prioritized over vertical-noise characterization. |
| 3.2 | 2026-12-24 | **VMT-IMPL-A8c2** configurable additional map-frame position measurement uncertainty (`additional_position_noise_{xy,z}_m`, zero by default) and a separate imperfect-navigation overlay (0.50 m horizontal). Tracking restored under XY-50 noise in replay (five seeds) and a live oval with RViz. EKF and policies unchanged. |
| 3.3 | 2026-12-24 | **VMT-IMPL-A7c** minimal ROS 2 processing-control action (`/vmt/track_markers`, `vmt/action/TrackMarkers`) with `STOPPED`/`RUNNING` states, `auto_start: true` default (`vmt_action_control_overlay.yaml` for `false`), single active goal, pending-image clearing, restart acquisition boundary, retained `/vmt/detections` publication while stopped (`idle_detection_publish_rate_hz: 2.0`), clock-reset/shutdown abort, reusable client `track_markers_client`, and RViz activity expiration while stopped. Validated on the canonical oval with RViz. Generic VMT control interface, independent of UAV Accelerator / `DetectObjects`. |

This document shall evolve alongside implementation and validation while preserving independence from LocalSLAM, GlobalSLAM and NAM estimator execution.
