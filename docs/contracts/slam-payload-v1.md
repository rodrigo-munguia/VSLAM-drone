# SLAM payload V1 contract

The standalone kinematics and configuration are implemented in FW-A4b. Fixed-wing Webots attachment and reference-pose verification are implemented in FW-A4c. Sensor measurement generation and ROS binding are proposed. The existing sensor and estimator boundaries are recorded in the [FW-A4a audit](../evidence/vslam-fw-a4a/REPORT.md).

## Frames and input

| Symbol | Axes or origin | Proposed identity |
|---|---|---|
| W | Geographical east, north, up, with the experiment's world registration and altitude datum | Registered world |
| B | Aircraft origin, forward, left, up (FLU) | Aircraft body, platform-scoped |
| M | Pivot fixed in B, with nominal mounting axes | Mount pivot |
| P | Payload origin, forward, left, up | Payload reference |
| C | Optical center, right, down, forward | `camera_optical_frame` for initial ROS binding |
| A | AHRS origin, FLU | `imu_link` in a dedicated experiment namespace |
| L | Laser emission origin, +X along the beam, +Z selected by assembly calibration | `tfa300l_link` in a dedicated experiment namespace |
| H | Optional altitude observation origin, with explicit world-up datum | Source-specific |

`T_XY=(R_XY,p_XY)` maps Y coordinates into X by `R_XY q_Y+p_XY`. Composition is right-to-left, and rotation columns are child axes expressed in parent coordinates. Use metres, seconds, radians and normalized active quaternions `[x,y,z,w]`. Treat both quaternion signs as the same rotation. ROS estimator frames have separate conversion rules. An optical label has geometric meaning and must be published consistently on Image and CameraInfo.

For future Webots integration each aircraft adapter supplies one finite registered `T_WB` at a committed simulation tick with a tick index and authoritative timestamp. The standalone calculation may evaluate a candidate for the next boundary before adapter commit. The payload output uses the same tick, epoch, world and time, and includes `T_WP`, `T_BP`, `T_WC`, `T_WA`, `T_WL`, limit flags and explicit validity. Velocity is optional and must state its origin, components frame and derivation. Aircraft dynamics own `T_WB`. The standalone `AircraftPose` carries only time in seconds and `Pose`; epoch, world and tick identity stay with the adapter. `initialize(config, aircraft)` and `step(state, aircraft)` return immutable candidate state. `observe(state)` retrieves its immutable snapshot. Its `relative_quaternion_xyzw` is `Q=R_MP`; the full relative pose is obtained from the pivot and offset equations below.

## Mount and internal geometry

Define fixed pivot transform `T_BM`, relative motion `Q(t)` about M, and nominal offset `d` expressed in the rotating payload axes. Let `T_MP=(Q,Qd)`. Then

```text
T_BP = T_BM T_MP
T_WP = T_WB T_BP
T_WC = T_WP T_PC
T_WA = T_WP T_PA
T_WL = T_WP T_PL
T_CA = inverse(T_PC) T_PA
T_CL = inverse(T_PC) T_PL
```

The last two transforms are constant. In V1, `T_PA=I` and P coincides with the dedicated payload AHRS. The aircraft flight-control AHRS on the physical multirotor remains body-mounted and does not inherit mount stabilization. Fixed wing already provides model attitude for B, so no separate simulated flight-control AHRS is required there. `T_WA` always comes from `T_WP` and `T_PA`, independently of the aircraft attitude source. Rigid mounting uses `Q=I`, so all of `T_BP` is constant. A fixed orientation is supplied by `R_BM`. For stabilization `p_WM=p_WB+R_WB p_BM` stays attached to the aircraft, and `p_WP=p_WM+R_WP d`. For each sensor `p_WS=p_WP+R_WP p_PS`. With angular velocities expressed in W, the payload velocity is

```text
v_WP = v_WB + ω_WB × (R_WB p_BM) + ω_WP × (R_WP d)
v_WS = v_WP + ω_WP × (R_WP p_PS).
```

For rigid mounting this reduces to `v_WB + ω_WB × (R_WB p_BP)`. An angular rate expressed in B must be rotated into W before the cross product. Moving the pivot or holding the payload origin fixed in W would change the physical mounting contract.

## Stabilization

Use projected aircraft forward as the primary heading policy. Normalize its horizontal projection `f`, choose world up `u`, and form the level target `R_WP*=[f,u×f,u]`. The optional fixed-world-heading reference uses a declared ENU horizontal forward direction and the same construction. A level reference rotates a sensor through its particular fixed extrinsic. Near a vertical forward axis retain the last valid heading and diagnose it. Require a valid initial projected heading or an explicit configured fallback heading. Unit vectors avoid heading-seam arithmetic.

Ideal stabilization is the mathematical reference `Q*=R_BMᵀ R_WBᵀ R_WP*`, with exact target orientation and no finite travel guarantee. For approximate stabilization use a single geodesic travel cone about the nominal mount, with `θ_max<π/2` in initial V1. Independent gimbal-axis stops are deferred. Use shortest rotations and a deterministic sign/axis tie convention at π. With `Log` and `Exp` denoting the SO(3) rotation vector and its inverse, the implemented update is

```text
b = Log(Q*)
Q_goal = Exp(clamp_norm(b, θ_max))
e = Log(Q_kᵀ Q_goal)
δ = clamp_norm((1−exp(−Δt/τ)) e, ω_max Δt)
Q_next = Q_k Exp(δ)
```

The cone lies within a geodesically convex ball for the proposed angle bound, so moving along the shortest geodesic between two allowed states respects both constraints. Test the bound and the tie handling numerically. `ω_max` bounds relative mount slew, while world payload rotation also contains aircraft rotation. Record travel and slew activity separately. Initialize approximate mode at the already travel-clipped target to avoid a synthetic startup transient. Initialize ideal mode at the exact target and rigid mode at the nominal orientation. The initial rate is unavailable. Later samples report the actual relative geodesic change per elapsed second. Travel activity means the target required clipping; rate activity means the filtered increment required limiting. The initial camera-axis direction comes from the assembly. Configuration must define time constant, rate and travel limits for approximate mode. Any example values are engineering hypotheses and carry no hardware calibration.

Use finite, strictly increasing simulation timestamps. The interval is the difference between successive samples and can vary. Equal-tick observation reads must be pure. Rejection leaves last committed aircraft and payload records intact. Reject invalid rotations, inconsistent clocks, nonincreasing updates, invalid limits, unknown versions and ambiguous or unsupported measurement geometry before it can generate observations. Resolve and hash input resources in the run manifest.

## Configuration and integration

Standalone loaders accept a packaged name or an explicit JSON path. Both resource types require integer `version: 1` and a lower-case hyphenated `id`:

- Assembly fields are `reference: "payload_ahrs_flu"`, `laser_axis: "+x"`, `compatibility`, and `camera/ahrs/laser` pose objects. A pose contains `position_m` and `quaternion_xyzw`. Inputs must be unit length within 10⁻⁶ and are normalized. `estimator_aligned` requires laser/camera origin coincidence within 10⁻⁹ m and beam agreement within 10⁻⁹ in unit-vector norm. `geometry_only` permits arbitrary fixed C/L poses and still reports alignment independently. Both require identity `T_PA`. Alignment addresses the existing range initializer, with calibration and other estimator assumptions still applicable.
- Payload fields are `sensor_assembly` and `mount`. The mount requires `mode`, `pivot` (the nominal `T_BM`) and `payload_offset_m` (the rotating `d`). Stabilized modes require `heading_policy`. `follow_aircraft` accepts optional `initial_heading_fallback_rad`; `fixed_world` requires `world_heading_rad` measured counterclockwise from east. Below a forward projection magnitude of 10⁻⁸, follow mode holds the last valid heading, or uses the configured initial fallback if needed. `approximate_stabilized` also requires positive `response_time_s`, `max_relative_rate_rad_s` and `max_relative_travel_rad` in (0, π/2). Rigid accepts neither heading nor limit fields. Ideal accepts heading with no limit fields.
- Custom assembly paths inside a custom mounting file resolve relative to that file. Duplicate, unknown, null and missing fields are rejected. Payload configuration remains independent of platform, mission, environment and atmosphere. The standalone replay command accepts `--payload NAME_OR_JSON`. Both fixed-wing mission launchers accept `--payload NAME_OR_JSON`. Device calibration and sampling configuration belong to FW-A5.

Use one aircraft child Pose and one assembly definition with no added collision or mass. The owning adapter sets the adjustable mount rotation before the step for the intended committed tick, also setting the kinematic aircraft pose for fixed wing. Verify actual world poses after the step before labeling truth or observations. A physical multirotor mount needs an explicit same-step timing demonstration or supported mechanism before claiming on-tick compensation, since its next physical body pose emerges during the step. Start its eventual integration with passive rigid parenting. Never overwrite physical aircraft pose to make the payload target match.

Sensor publishers read the committed device/sample poses and stamp their actual simulation acquisition boundary. Different sensor rates are allowed. Use explicit scheduling on Webots step multiples, one simulation clock and acquisition-time metadata. Keep older samples stamped at their acquisition boundary and never relabel them as fresh. Ground truth uses actual committed P/C/A/L and retains separate B truth. For evaluation use the estimator's reference origin and epoch transform, including the altitude latch, independently of geographic truth.

## Initial sensor boundary

Use the existing camera intrinsics and optical projection once matching Webots render geometry and frame identity are verified. Align A with P and initially co-locate its origin with the estimator reference. Configure the fixed camera lever and rotation consistently in both SLAM stages. Begin with a laser emitter co-located with C and beam parallel to optical +Z. Publish true slant distance, validity and acquisition stamp. Terrain hit and local horizontal-plane suitability are separate issues. Disable altitude-as-depth fallback in the initial laser experiment. Preserve the independent positive-up altitude observation and EKF home latch. For a nonzero mount, an aircraft-origin GPS height or aircraft-FLU velocity needs deterministic origin and frame conversion or an experiment configuration that disables that aid. Preserve established initialization and mapping interfaces with payload-reference meanings. Do not mix aircraft-aid and payload-aid samples under one frame label.

Camera renders from C, AHRS orientation is measured from A, and laser bounds are evaluated along L. Atmospheric disturbances affect aircraft pose, stabilization affects mount pose, and measurement errors belong to individual sensors.

## Fixed-wing Webots attachment

Payload-enabled execution stages a private copy of the existing fixed-wing PROTO. The `PAYLOAD_MOUNT` pivot uses configured `T_BM`. Its `SLAM_ADJUSTABLE` child carries Q in the exposed `slamMountRotation` field. A `SLAM_PAYLOAD` child translates by d without a second rotation. Its `SLAM_AHRS`, `SLAM_CAMERA_OPTICAL` and `SLAM_LASER` children use the respective fixed assembly poses. The default execution stages the original PROTO directly. The physical multirotor uses its own attachment adapter as described below.

The native controller uses the existing aircraft model and A4b calculation. The stage initializes the mount field before tick zero. Later steps evaluate the validated aircraft and payload candidates at one simulation time, queue Q and the aircraft pose, step once, and read the actual global transforms through the Supervisor. Post-step validation failure retains the last verified records and terminates at that boundary. Webots may already have advanced. The logged `aircraft_tick` resolves B in the enclosing aircraft row. Per-sample `actual` contains global M/P/A/C/L poses as translation and active XYZW. `expected_payload` comes from A4b, `commanded_mount_axis_angle` is the queued local Webots rotation, and residuals cover pose, attachments, internal transforms, beam and time. Actual relative rotation and actual laser direction are obtained from read-back. The associated limit activity and target come from the standalone response. The controller uses the staged exact byte pair and does not reopen custom source paths.

The default marker geometry and axis clear the aircraft visual envelope at the tested orientations, including an analytical screen across the 35° approximate travel cone. The marker rod is an inspection glyph along the optical axis. Remove it for sensor use and validate the full rendered camera footprint, emitter no-hit behavior and device-specific axis conversion in FW-A5. [FW-A4c evidence](../evidence/vslam-fw-a4c/REPORT.md)

FW-A5a adds an opt-in native recording mode on the same hierarchy. The dedicated InertialUnit lives at A. The raw IMU uses that co-located I reference, independently of the aircraft attitude source and AHRS channel. See the [native sensor contract](slam-payload-sensors-v1.md) for actual camera, range, inertial sources and timing.

## Physical multirotor attachment

On the audited Earth native multirotor launcher, the existing Mavic `bodySlot` accepts a massless reference subtree. The named `mc-mavic` attachment supplies the platform pivot and offset independently of the selected mount response and internal assembly. Both velocity and unified executors use the same physical boundary. The physical controller computes Q from the most recently committed body pose and holds it during the next 8 ms interval. Even ideal mode is a previous-body target on this platform. The measured body and actual device references at the end of the interval are authoritative. `input_body_tick` records the previous state used by the mount and never substitutes its timestamp for acquisition time.

## ROS frame export

The shared ROS adapter publishes payload-internal calibration edges on `/tf_static`. Actual aircraft, mounting pivot and payload references are exported separately as pose-only truth. The mounting relationship remains time-varying in stabilized mode. See the [ROS contract](slam-payload-ros-v1.md).
