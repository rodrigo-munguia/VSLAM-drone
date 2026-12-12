# VSLAM-MISSION-A0 — Unified aerial mission scripting and continuous-flight architecture

**Status:** Static audit complete · **GO for MISSION-A1**  
**Baseline:** `ab5630d` plus the working tree, including the fixed-wing slices and independent Zaca work  
**Decision:** [Unified aerial mission architecture ADR](adr/unified-aerial-mission-architecture.md)  
**Predecessors:** [FW-A0](vslam-fw-a0-audit.md) · [FW-A1](vslam-fw-a1-report.md) · [FW-A2a](vslam-fw-a2a/REPORT.md)

## Executive summary

Share the mission description, geometry, validation diagnostics and experiment records. Give each platform its own guidance and reference adapter. Preserve the legacy multirotor executor and start with a separate opt-in mission entry point. For continuous multirotor experiments, first prove an exclusive velocity-and-yaw adapter using the existing `cmd_vel` branch. If the benchmark needs synchronized position, velocity and acceleration reference tracking, extend the high-level reference source feeding the existing unified cascade. Both existing `pointa` branches settle at every target. Neither exposes a multi-leg fly-through contract.

Start MISSION-A1 with versioned JSON, strict semantic checks and explicit capabilities. Then compile tangent lines and arcs and validate fixed-wing and multirotor adapters independently. Forward-oriented multirotor flight starts as a tangent-heading policy over holonomic tracking. A separate lateral-velocity preference can be evaluated later. Runtime tracking performance, command latency and comparative SLAM outcomes remain unverified in this static slice.

## A. Current multirotor mission execution · repository evidence

| Stage | Source and observed behavior |
|---|---|
| Configuration and parse | [launch2.sh](../launch2.sh) passes the plan override to [quad_experiment.launch.py](../src/ekf_monoslam_bringup/scripts/quad_experiment.launch.py), which selects `Control_plan_path` or the installed `control_plan.txt`. [ControlQuad::load_control_plan](../src/control/src/control_component.cpp) skips blanks and leading comments, separates comma-delimited command names and converts positional arguments with `stod`. The parser does not provide a typed arity/unit/error contract. The command handler indexes arguments directly. |
| Sequencing | `ControlQuad::Control_Loop` polls a run flag with a 100 ms wall sleep and invokes blocking `execute_cmd`. Success advances the index, and failure or end-of-file clears running. There is no loop primitive, automatic rewind, or simulator shutdown. Repeated points in [control_plan.txt](../control_plan.txt) and the [working-tree Zaca rectangle](../control_plan_zaca_b1_rectangle_70m_continuous.txt) are literal rows. `control_run_service` uses `SimpleServ`: `r` toggles execution, `i` coordinates reinit/reload and resets the index, `h` recovers a coordination hold, and `c` signals the legacy close-loop event. The boolean signals handling, not a flight outcome. [Service definition](../src/interfaces/srv/SimpleServ.srv) · [Keyboard caller](../src/keyboard/src/keyboard_node.cpp) |
| `pointa,x,y,z,yaw` | Mission X is east relative to GPS spawn, Y is negative north, and Z is up relative to spawn. `mission_args_to_gps_enu` adds the ENU spawn after flipping mission Y. Legacy `go_point` compares yaw in radians to the feedback source's initial heading convention, with wrapped error. Unified `go_point_unified` logs the yaw argument but sends only absolute ENU XYZ. Treat spawn-relative Z as a datum offset, not terrain AGL. [Mission conversion](../src/control/src/mission_enu.hpp) · [Sensor callbacks](../src/control/src/control_sensor_callbacks.cpp) · [Dispatch](../src/control/src/control_commands.cpp) |
| Legacy `go_point` | Samples selected pose, computes braking-constrained position→body velocity, adds altitude control and bounded yaw-rate demand, flips lateral output at the legacy bridge and sends `geometry_msgs/Twist`. Normal completion needs positional/yaw bands plus horizontal speed <0.50 m/s and vertical speed <0.45 m/s for ten nominal 50 ms iterations. A close-loop event is a separate early-success branch. Completion sends a zero twist. [Tracking, braking and dwell](../src/control/src/control_commands.cpp) |
| Unified `go_point_unified` | `Unified_mission` defaults true in the node. After GPS spawn latch, a `UnifiedTrajectory` request contains target XYZ and request ID. The C++ client waits for service and ACK, then polls for matching `SETTLED`; rejects, failures, cancellation or timeout end the request. Timeout defaults to 120 s steady-clock and polling sleeps 50 ms wall time. Operator stop cancels; the coordinated pause can park and reissue the same absolute target with a new ID. ACK means accepted, distinct from physical arrival. [Client and status callback](../src/control/src/control_commands.cpp) · [Service](../src/interfaces/srv/UnifiedTrajectory.srv) · [Status](../src/interfaces/msg/UnifiedTrajectoryStatus.msg) |
| Driver trajectory | `MavicDriver.__unified_trajectory_service` enters unified ownership, calls `TrajRequestManager` and starts a straight rest-to-rest `JerkLimitedTrajectory`. Duplicate active/settled IDs are idempotent, another active ID is rejected as busy, and moving starts above 0.25 m/s are rejected. `MavicDriver.step` samples position, velocity and acceleration using Webots time and feeds `unified_step`. At the endpoint it holds final XYZ with zero feedforward and requires 0.5 s in the position/speed bands (0.5 m horizontal, 0.3 m vertical, 0.2 m/s horizontal/vertical). Finite position-setpoint messages clear trajectories, so they are a competing ownership path, not a benign reference override. [Driver](../src/webot_package/webot_package/webot_robot_driver.py) · [Request manager](../src/webot_package/webot_package/traj_request_manager.py) · [Polynomial trajectory](../src/webot_package/webot_package/jerk_limited_trajectory.py) · [Settle logic](../src/webot_package/webot_package/traj_settle.py) |
| Takeoff and landing | `TakeOff` retries the driver's `webot_service` arm, requests unified latch in unified mode, then waits 2 s wall time. Driver `t` sets thrust and clears landing. Unified takeoff is arm/latch only; a subsequent target supplies the climb. `Land` sends `l` asynchronously, exits unified mode and lets the legacy descent path cut motors below 0.2 m spawn-relative. It advances dispatch without confirmed touchdown. [Sequencer](../src/control/src/control_component.cpp) · [Driver service and mixer](../src/webot_package/webot_package/webot_robot_driver.py) |
| Other script commands | `pointV(x,y,z,yaw)` tracks a visual marker via `go_point_using_visual_mark`, not a continuous geographic path. `ExploreArea(x_a,y_a)` builds a local sweep around the current pose and calls legacy `go_point` for each item. `RecHome` starts GlobalSLAM capture, explores and returns via legacy navigation, then waits for capture finalization. `GoHome` activates loop handling and calls legacy home navigation, optionally exploring from cached uncertainty. These special paths do not dispatch through the unified point interface. [Commands](../src/control/src/control_component.cpp) · [Special navigation](../src/control/src/control_commands.cpp) |
| SLAM and feedback | `StartSLAM`/`StopSLAM` send async SetBool to `Ekf_enable_service`; `ActivateVisualUpdate` and `StartUncertainty` send legacy EKF commands `v` and `u`. In legacy tracking, `Slam_feedback=false` uses Webots GPS/IMU. True chooses odometry (default, checked frames/epoch) or legacy Robotstate pose. Odometry mode still takes uncertainty radius from Robotstate for home exploration. Unified trajectory tracking feeds on native GPS/IMU inside the driver, independently of the C++ pose-feedback selection. This is a key distinction for benchmarks. [Configuration](../config/quad_params.yaml) · [Feedback contract](history/A3_control_feedback_contract.md) · [Callbacks](../src/control/src/control_sensor_callbacks.cpp) |

```mermaid
flowchart LR
  P["launch2 / quad_experiment → Control_plan_path"] --> L["ControlQuad loader and command index"]
  L --> C{pointa mode}
  L --> S["TakeOff / Land / SLAM services and special home or visual commands"]
  C -->|legacy| V["go_point → body Twist → velocity / attitude loops"]
  C -->|unified| R["go_point_unified → UnifiedTrajectory ACK"]
  R --> T["MavicDriver → rest-to-rest sampler → unified_step"]
  V --> M["MavicDriver attitude and motor mixer"]
  T --> M
  V -->|bands + dwell or loop event| L
  T -->|matching SETTLED with physical dwell| L
```

The controller moves continuously *within* a point-to-point segment. The terminal braking, low-speed gates, and independent next-segment start impose stop-and-go route behavior. The Zaca filename does not establish a fly-through executor.

## B. Multirotor capability and integration boundary · repository evidence

| Capability | Implemented surface and constraint |
|---|---|
| Position and changing position reference | `unified_position_setpoint` uses an unstamped ENU `Vector3` as a hold target. A new finite point cancels active trajectory and zeros legacy twist. It can receive successive points, but each is interpreted as a hold and has zero feedforward. Internal `unified_step` already accepts time-varying ENU position. |
| Velocity | `cmd_vel.linear.x/y` is forward/left body horizontal velocity. Driver uses live yaw to map GPS ENU velocity and rotate acceleration. Publish a world-frame demand only after rotation into the measured body heading. `linear.z` drives a vertical-reference/climb law with hysteresis and deadbands, so it is not a transparent ENU Z-velocity tracker. No external unified world-velocity stream exists. |
| Continuous references and feedforward | The simulation-time trajectory sampler already feeds (p_d,v_d,a_d) into `unified_step`. The cascade adds position feedback to velocity feedforward and acceleration feedforward once, with horizontal norm and vertical saturation. The public trajectory service submits only an endpoint. The diagnostic `accel_setpoint` is ENU XY, owns attitude instead of blending with the velocity loop, and expires on a 0.5 s wall-time clock. |
| Yaw and attitude | Legacy `Twist.angular.z` is yaw-rate reference against gyro. `go_point` implements an upstream wrapped yaw-error loop; no standalone absolute-yaw input exists. In unified mode yaw rate is fixed to zero, which damps rotation without tracking an absolute heading. Diagnostic `attitude_setpoint` accepts roll/pitch radians only. The low-level PD, slew limit and mixer already control roll and pitch. |
| Constraints | Driver constants include 2.5 m/s² horizontal acceleration cap and 12° combined tilt target for acceleration conversion, ±15° diagnostic attitude clamp, 25°/s attitude setpoint slew and mixer clamps. Actual trackable acceleration needs margin below both the tilt-derived and acceleration limits. Unified default plans use 5 m/s XY, 1.5 m/s Z, 0.8 m/s² acceleration and 2 m/s³ jerk, with a separate 5.5 m/s XY tracker cap. Existing legacy plan YAML caps XY at 3 m/s and yaw command at ±0.2 rad/s; these are high-level configuration defaults, not measured plant limits. |
| Timing and interpolation | Driver reads native sensors, calls `spin_once(timeout_sec=0)` once per physics tick and keeps latest command; representative aerial worlds use 8 ms. Trajectory evaluates analytic polynomial phases at simulator time. Legacy outer publication uses ~50 ms wall sleeps, diagnostics use wall expiry, and GPS/IMU delivery and executor scheduling add sampling age. The URDF requests 30 Hz GPS publication and has no explicit rate in its IMU plugin stanza. Effective rates, load-dependent latencies and lost commands are unmeasured here. Plain `Twist` and position `Vector3` have no source stamp or freshness policy in their callbacks. |
| Ownership and preemption | Unified ignores `cmd_vel` and diagnostic attitude/acceleration. `webot_service` `u` latches hold, `x` exits to legacy, and `y` cancels the trajectory into a hold. Rest-to-rest manager is intentionally busy on a different active ID. Finite hold updates can replace the active mode; neither topic provides timed continuous-flight ownership semantics. The keyboard also publishes twist. |

Sources: [driver callbacks and tick](../src/webot_package/webot_package/webot_robot_driver.py) · [unified cascade and constants](../src/webot_package/webot_package/unified_position_control.py) · [legacy control](../src/control/src/control_commands.cpp) · [launch profile and arguments](../src/webot_package/launch/robot_launch.py) · [URDF](../src/webot_package/resource/webot_robot.urdf) · [Earth world](../src/webot_package/worlds/earth_aerial.wbt).

| Alternative | Reuse, timing and behavior | Risk and decision |
|---|---|---|
| A. Stream ENU hold points | Existing topic and position cascade. Sample ahead of the aircraft and update regularly; zero feedforward makes lag and corner error depend on lookahead and position gain. Messages reset trajectory ownership and can flood the tick callback. | Medium. Diagnostic comparison only; weak time/reference reproducibility, no yaw. |
| B. Continuous velocity + yaw rate | Use native velocity/attitude/mixer, rotate ENU demands into the measured body frame, add cross-track and altitude feedback outside the driver. Use sim-time sampling, stamp the guidance input and measure ingress age. Vertical deadbands and lack of additive acceleration feedforward limit precision. | **First flight probe.** Low modification burden only with exclusive legacy-mode ownership, fresh measured yaw and explicit timeout/stop behavior. Protect existing plan, keyboard and diagnostic producers from concurrent ownership through an opt-in launch configuration. Suitable for a constant-height initial benchmark. |
| C. Reuse unified trajectory tracker | Keep `unified_step`, its feedforward and saturation. Add a distinct opt-in reference source for synchronized ENU $p,v,a$ sampled at the physics tick. Add yaw-rate input to this branch only when needed. The existing straight trajectory and ACK/settle lifecycle remain intact. | Medium, localized. Preferred next step if B misses tracking/altitude or repeatability acceptance. A route template or run ID needs acknowledged activation and cancellation; feeding endpoint services repeatedly defeats continuous motion. |
| D. New high-level guidance mode | A new path follower/lifecycle generates B or C references and owns continuous transitions. Requires start/replace/cancel semantics, source arbitration, and timestamp/epoch reset. Guidance ticks on simulator time or explicitly gated stamped snapshots. | Necessary at the mission layer; additive and independently selectable. Keep controller input contract specific to each platform. |
| E. Change low-level controller | Could alter yaw, attitude or mixer dynamics, requiring new identification, retuning and regression. | Defer unless an instrumented B/C trial shows a specific unresolved limitation. Existing yaw-rate and attitude loops provide the required starting authority. |

## C. Forward-oriented multirotor · proposed

Start with `path_tangent` heading applied to a holonomic path follower. Command world velocity from tangent speed plus bounded cross-track correction, then rotate into body XY with measured yaw. Use a rate-limited shortest-angle yaw loop, with optional feedforward $v_g\kappa$ where the path is smooth and track capture is established. Prevent yaw error at entry from triggering a sudden lateral command with an explicit acquisition phase and speed/yaw limits. At near-zero horizontal speed use the declared entry tangent or hold the last valid heading; stationary rotate is a distinct action.

Longitudinal acceleration then tends to produce pitch. Centripetal and corrective acceleration require roll and can require some lateral body velocity. For an ideal level turn $a_{lat}=v_g^2/R$, inward tilt is approximately $\arctan(a_{lat}/g)$, and tangent yaw rate is $v_g/R$. At 4 m/s and R=65 m these are 0.246 m/s², 1.44°, and 0.0615 rad/s. Reserve attitude and rate headroom for transients. The actual acceleration direction follows tracking errors and disturbances as well as nominal curvature.

A stricter `forward_oriented` option can bound lateral reference or monitor $\lvert v_{\mathrm{body},y}\rvert$ and trade cross-track correction against alignment and reduced speed. It is a guidance preference and must still allow inward roll and lateral correction. Measure lateral body speed, heading error, cross-track error and loss of progress before adopting additional restrictions. Existing interfaces justify no new low-level mode for the first trial. Fixed heading, rate-limited explicit heading, and look-at-target are separate heading policies. Reject look-at singularity or hold last heading by explicit policy when the target is vertically coincident. Lateral/backward operation is available conceptually when heading is decoupled from travel, subject to executor capability. Hover and rotate-in-place retain position hold and dedicated timing.

## D. Established mission systems · external documentation

The table distinguishes the MAVLink 2 mission exchange and current common dialect, QGroundControl's documented master file schema, ArduPilot's rolling vehicle docs with explicit versions where provided, and the PX4 **v1.16** release guide. It does not establish cross-version interoperability or claim runtime testing.

| System and layer | Navigation, geometry and actions | Portability lesson |
|---|---|---|
| MAVLink 2 mission protocol and current `common.xml` | Exchanges ordered items with `MISSION_COUNT`, `MISSION_REQUEST_INT`, `MISSION_ITEM_INT` and `MISSION_ACK`; reports current/reached separately. Commands include waypoint hold/acceptance/pass behavior, spline and circular arc, timed/turn-count/unlimited loiter, takeoff/land, speed kind and change, yaw/ROI, `DO_JUMP`, and VTOL takeoff/land/transition. `DO_ORBIT` is a guided command with its own semantics. Frame and altitude datum are explicit: global absolute, relative-to-home, terrain-relative, and local frame encoding where supported. | Transport acceptance, item support and physical completion are different contracts. The mission dialect's clockwise-positive arc convention differs from this proposal's ENU sign. Discrete ROI commands may target a mount or vehicle depending on implementation. [Mission protocol](https://mavlink.io/en/services/mission.html) · [Common command and frame definitions](https://mavlink.io/en/messages/common) |
| QGroundControl, master .plan schema | Authoring file is JSON with mission, optional fence/rally and vehicle/firmware context. Sequenced `SimpleItem` entries carry command/frame/params. `ComplexItem` survey and corridor scan hold authoring inputs and generated transects/items. Survey uses polygon, camera and line spacing. Corridor uses polyline and width. Both expose turnaround extension; survey supports alternate transects for fixed wing and hover/capture for multirotors. Vehicle context governs displayed actions including takeoff/landing patterns. VTOL plans use vehicle metadata and command items, while mode execution belongs to the autopilot. | Keep route authoring and generated geometry separate. Store compiled items for audit. A turnaround distance in the UI is not a dynamic clearance or curvature proof. [Plan schema](https://docs.qgroundcontrol.com/master/en/qgc-dev-guide/file_formats/plan.html) · [Survey](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/plan_view/pattern_survey.html) · [Corridor](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/plan_view/pattern_corridor_scan.html) · [PX4 VTOL plan workflow](https://docs.px4.io/v1.16/en/flight_modes_vtol/mission) |
| Mission Planner and ArduPilot Copter AUTO | Mission Planner authors/uploads commands; Copter runs AUTO, with S-curve cornering between ordinary waypoints, acceptance and acceleration/jerk limits, and explicit delays causing stops. Spline waypoints are Copter-supported; documented arc execution is **Copter 4.7+** and can fall back to a line after incompatible predecessors or resume. `LOITER_TURNS` is circle behavior, while timed or indefinite loiter can mean hold. The vehicle command table also covers takeoff, land, speed, heading/ROI and jumps with vehicle caveats. | Adjacent items affect fly-through feasibility. For reproducible experiments, reject incompatibility rather than silently replacing an arc. [Mission Planner Flight PLAN](https://ardupilot.org/planner/docs/mission-planner-flight-plan.html) · [Copter AUTO](https://ardupilot.org/copter/docs/auto-mode.html) · [Copter command support and version caveats](https://docs.ardupilot.org/copter/docs/common-mavlink-mission-command-messages-mav_cmd.html) |
| ArduPilot Plane and QuadPlane AUTO | Plane's L1 navigation and waypoint radius influence turn anticipation and path capture. Loiter is a flyable circle in fixed-wing operation. QuadPlane adds VTOL takeoff/landing, mission transition actions and configuration-dependent hover/loiter. | Mode changes alter capabilities and need physically feasible entry/exit. Capability checks should be platform- and mode-specific. [Plane navigation](https://ardupilot.org/plane/docs/navigation-tuning.html) · [QuadPlane AUTO](https://ardupilot.org/plane/docs/quadplane-auto-mode.html) |
| PX4 v1.16 multicopter | Mission uses jerk-limited trajectory generation with rounded acceptance and bounded velocity/acceleration/jerk. Yaw is a separate policy/waypoint concern, with yaw mode and yaw readiness configuration. The mission command guide lists accepted items and caveats, including ignored waypoint pass parameter and unsupported local mission frames. Guided `DO_ORBIT` is separately documented. No general Copter-style spline/arc mission support is established by the v1.16 accepted list. | A message accepted by a parser can still have ignored parameters or be inactive for the vehicle. Separate path progress from heading and action completion. [MC mission](https://docs.px4.io/v1.16/en/flight_modes_mc/mission) · [Trajectory configuration](https://docs.px4.io/v1.16/en/config_mc/mc_trajectory_tuning) · [Parameter reference](https://docs.px4.io/v1.16/en/advanced_config/parameter_reference) · [Guided orbit](https://docs.px4.io/v1.16/en/flight_modes_mc/orbit) |
| PX4 v1.16 fixed wing and VTOL | Fixed wing tracks waypoint legs with an NPFG-related switch distance, speed-dependent anticipation and circular loiter. Mission takeoff/landing use their own behavior and feasibility checks. VTOL mission handles VTOL takeoff/landing and mode transitions, including using the next waypoint heading for VTOL takeoff transition instead of the corresponding command parameter. | Share route intent, not controller laws. Supported actions depend on active mode and firmware. [FW mission](https://docs.px4.io/v1.16/en/flight_modes_fw/mission) · [VTOL mission](https://docs.px4.io/v1.16/en/flight_modes_vtol/mission) |

Adopt typed items, explicit coordinate datums, capability checking, compiled patterns and separate accepted/active/completed events. Keep this repository's files independent of MAVLink IDs, wire protocol, vendor file formats and external autopilots.

## E. Common mission contract · proposed

Use strict JSON `schema_version: 1` for the authoring document and a separately versioned execution profile. Python JSON already serves fixed-wing fixtures. PyYAML is already used for the ROS bringup and declared in the working-tree Webots package, so YAML remains appropriate for ROS parameters. A second authoring syntax would add duplicate-key, scalar and canonicalization rules for slight current benefit. Reject duplicate keys, unknown fields/types and nonfinite numbers, and normalize using explicit versions and SI units. [Existing fixture loader](../src/webot_package/webot_package/fixed_wing_webots.py) · [YAML bringup](../src/ekf_monoslam_bringup/scripts/quad_experiment.launch.py) · [Package dependencies](../src/webot_package/package.xml)

| Input | Contract |
|---|---|
| Mission geography | Ordered, typed items with stable IDs, a named registration and altitude datum. Authoring XY uses local ENU meters; heading is CCW from east, angles serialized in degrees only in explicit `*_deg` fields. Model/guidance internals use radians. World Z is site-specific local height. Home mode adds a declared, latched home Z; uses the registered ENU XY origin, which may be bound to home explicitly. Bind registration to a site origin, ENU orientation and vertical datum. Future WGS84 import requires an explicit geodetic origin and vertical transform. AGL is reserved until the terrain/vertical-datum contract exists. |
| Execution profile | Separately select platform and its vehicle limits, guidance, speed default/overrides, heading policy, navigation source, entry and terminal/cancel policy. Environment registers the route frame and terrain and can be selected independently within compatible sites. Payload mount, disturbances and SLAM settings are separate run inputs; a mission profile may reference them only through run composition. |
| Speed | Profile default and optional per-segment overrides are typed `ground_horizontal` or `air_total` with distinct `target_mps` and optional `max_mps`. MC normally uses ground-horizontal speed; FW commands total airspeed. Start/end ramps specify distance or settle transition and are resolved by the profile within bounded acceleration/jerk. A requested target is distinct from an enforced maximum. A speed-change action is a keyed override at a segment boundary, never a jump in realized speed. Reject unsupported speed kind, target above max, and unsatisfiable transitions. |
| Altitude | `world_up` or `home_relative_up`; path endpoints or altitude knots describe $z$s$$, then validated interpolation supplies $dz/ds$. Resolve slope changes with finite vertical velocity and acceleration; dynamic scheduling may soften rates within an explicit tolerance. True vertical takeoff/landing is an action outside the horizontal path. No automatic AGL fallback. |
| Waypoint arrival | `stop` = reach acceptance bands and satisfy low-speed dwell before advancement. `fly_through` = positive-progress gate near the point and feasible tangent continuation, no dwell. Reject non-tangent exact-through joins at positive speed. `rounded` = tangent fillet with declared radius and local clearance, accepting the blend rather than visiting the corner. `orbit` = explicit tangent acquisition onto a directed circle and lap/exit event; stationary hold is an explicit hover, never a substitute for orbit. |
| Heading | `path_tangent`, `fixed`, `explicit` (declared knots with rate-limited interpolation), `look_at` (registered target) and `aircraft_managed`. Course refers to horizontal velocity or reference tangent. Heading is the body forward azimuth. FW uses aircraft-managed heading; wind correction may change heading relative to ground course. MC tangent heading aligns primarily with reference velocity, with actual horizontal velocity and lateral body speed logged to assess alignment. Near zero, keep last valid heading or use declared entry heading. |
| Actions and capabilities | Tagged actions include `hover`, `rotate_in_place`, `vertical_takeoff` and `vertical_land` where supported. Lateral/backward travel is generally translation plus independent heading, with optional future explicit maneuver constraints. Reserve fixed-wing takeoff/landing and `vtol_transition` for later. Load a small immutable platform capability record, optionally scoped to a VTOL flight mode. Reject unsupported actions at item path and mode during validation. No auto-substitution. |

**Lifecycle.** Validate authored inputs, compile geometry, validate profile and environment, initialize the platform and acquire the declared entry corridor or initial state. Track segment/progress and emit accepted, entered, reached/settled, lap, action, completed, cancelled and failed events as appropriate. Stable IDs and an execution epoch correlate acknowledgments and snapshots. For a finite circuit, increment laps only on directed crossing of the entry seam after forward progress; repeat count is explicit. After completion, clear mission status separately from simulator shutdown. A profile must provide a feasible continuation, an explicitly acquired bounded terminal hold/orbit, or an explicit simulator termination at an admissible airborne boundary. A moving fixed-wing cancellation uses a prevalidated continuation or stops the simulation at its current valid airborne state. No stationary guidance state is inserted. MC cancellation selects controlled braking/hold only when supported. Failed steps emit diagnostics and stop at the last valid state if no declared continuation is feasible. Stale commands and clock reset invalidate mission ownership.

## F. Geometric path design · proposed

Use horizontal arc length $s$ in meters and evaluate a sample `(enu, tangent_xy, curvature, z, dz_ds, segment_id, s, total_length)`. Attach normalized speed/heading annotations to segments by ID and $s$; keep scheduled time and actual progress separate from space. Positive curvature turns left (CCW viewed from above). Lines have constant tangent and zero curvature, arcs use center/radius/start angle/signed sweep and curvature `sign(sweep)/radius`. An orbit is a full-turn arc with explicit direction, entry phase and lap budget. Closed circuits wrap parameterization while lap count remains unwrapped. Seam must join position, tangent, and altitude, with endpoint speed/altitude-rate compatibility checked for repeated passes.

A rounded polyline compiles to tangent lines and circular fillets. For heading change Δ, trim $R\tan(\lvert\Delta\rvert/2)$ on each adjoining leg, then check adjacent trims share available length, the requested radius is feasible, and obstacles leave clearance. Reject near-reversals and coincident points or require a declared turn primitive. Preserve source item IDs at both ends of generated segments. Time-independent altitude knots and their interpolation are resolved once with known endpoint slope behavior. Spline, figure eight, racetrack, lawnmower and corridor designs can compile into path elements, with figure eight retaining branch identity. Spirals or helices can later extend curvature and altitude profiles. Stationary and pure vertical actions belong to the executor rather than to zero-length path samples.

| Geometry alternative | Decision |
|---|---|
| Tangent line/arc, anticipatory guidance | **Initial representation.** Exact length/projection and few parameters. Curvature jumps at a join even though tangent is continuous. Use bounded lookahead or scheduled curvature anticipation and validate resulting tracking corridor; an exact track at nonzero speed through a curvature step is physically unattainable with finite bank/jerk. |
| Explicit curvature ramps/clothoids | Add when observed tracking error, roll travel or jerk requires a guaranteed continuous curvature reference. Extra turn space and clearance must be rechecked. |
| Spline | Later authoring feature where useful for complex shapes. Arc-length inversion, curvature bounds, overshoot and self-intersection identity add complexity; no reason to require it in the baseline. |

Projection is bounded to the active segment and a small reachable neighborhood using progress/direction hysteresis. Lookahead may cross joins and wrap a closed loop. Use an oriented transition plane plus cross-track tolerance; never choose the globally closest branch once acquired. For acquisition, require an explicit segment and tangent gate or a feasible connector selected with deterministic tie-breaks. Use analytic line/arc projection, bounded sweeps, scale-aware distance/join tolerances and reproducible tie handling at angular wrap, endpoints and arc centers. Altitude grade and close-seam continuity must be verified separately from XY tangency.

## G. Platform guidance and H. Feasibility

**Fixed wing.** [FW-A2a's native adapter](../src/webot_package/webot_package/fixed_wing_webots.py) already submits a model `Command(airspeed, bank, flight_path_angle)` before each 8 ms Supervisor advance. Replace the test-command provider only in the opt-in mission path. Project onto the active path, advance a continuous progress estimate, and use lookahead and bounded cross-track feedback to estimate a desired turn rate. For steady calm horizontal motion, left-positive course rate is $v_g\kappa$, and right-positive bank feedforward is $-\arctan(V^2\kappa/g)$ when $V=v_g$. The A1 climb/load model applies beyond that approximation. A local altitude grade yields a climb reference (approximately `atan(dz/ds)` in calm air when tracking), with bounded altitude feedback and rate/airspeed protection. Anticipate curvature changes with a finite roll horizon. Report command versus realized airspeed, bank and flight-path angle. Direct pose writes remain the Webots adapter's responsibility after model stepping. Future wind guidance solves feasible ground course from air-relative velocity plus wind; use actual horizontal ground speed for progression and account for drift, crosswind authority and inability to make headway. [Model and signs](../src/webot_package/webot_package/fixed_wing_model.py) · [FW-A0 turn contract](vslam-fw-a0-audit.md)

**Multirotor.** The same reference yields ENU velocity plus correction and a separate heading reference in the pilot integration. If that path falls short, feed timestamped position, velocity and acceleration references to the existing unified cascade through a dedicated opt-in owner. For reference differentiation, the horizontal feedforward is $\dot v_g T+v_g^2\kappa N$, with left normal $N$. Include altitude-rate and acceleration from the profiled altitude law. Sample consistently inside one simulation tick where practical. Verify yaw-rate integration and timed ownership before permitting keyboard takeover or concurrent ROS producers. Use existing stop-and-go executor when stop/dwell parity is the objective.

**VTOL.** An action may request a future transition to a named flight mode within a declared corridor. Capabilities depend on confirmed mode and future guards (speed, altitude, mode completion, entry/exit geometry). An ACK can indicate request acceptance and a separate completion event can switch mode. A1 reserves a diagnostic for deferred types. No generalized hybrid-mode framework is needed.

| Validation level | Preflight checks | Runtime or numerical validation |
|---|---|---|
| Structural and semantic | Version, fields, IDs, finite numbers, registration, datum, action/capability vocabulary, sequence, repetition and terminal/cancel policy compatibility. | Session ownership, stale data, confirmed action events and coherent simulator clock. |
| Geometry | Nondegenerate lines/arcs, tangent and altitude joins, valid lap seams, adequate blend distances, footprint and clearance along nominal path including entry/exit. Validate the swept corridor against registered terrain/obstacle assets using a stated tracking margin. | Captured branch/progress, tracking tube and obstacle proximity with actual state. Terrain map coverage and resolution are prerequisites to claiming clearance. |
| MC dynamics | Speed, combined horizontal and vertical accel, jerk, tilt headroom, slew, yaw rate, vertical speed, and braking distance to stationary actions. Approximate constraints include $v_g^2\lvert\kappa\rvert\le a_{\mathrm{lat,max}}$, $\lvert v_g\kappa\rvert\le\dot\psi_{\max}$ when tangent-heading, and $v^2/(2a)$ as only a lower-order stop-distance estimate. Include line-to-arc changes, jerk-limited braking and response lag. | Test moving acquisition, roll and heading lag, vertical deadbands, dropout handling, saturation tracking and settle without other command owners. |
| FW dynamics | Airspeed/stall/load, bank and bank-rate, shallow climb/sink, positive forward flight and valid terminal continuation. Calm steady radius floor scales with $V^2/(g\tan\lvert\mu\rvert)$; protect reserve under simultaneous climb and bank. For 15 m/s and 35° the nominal minimum radius is about 32.8 m; slowing is bounded by stall margin. | Numerically simulate capture, roll-in/out, turns, climb transitions, cross-track and future wind/failure cases. Use realized aircraft and payload truth when checking clearance and evaluating tracking. |

Reject infeasible combinations with item ID, limiting quantity and available margin. A future explicit adjustment policy may change speed or geometry deterministically, with the original and resolved values, algorithm version and reasons retained. Default behavior is rejection or policy-constrained controller response inside the validated track corridor, not silent mission editing.

## I. Legacy compatibility and J. SLAM experiments

| Migration option | Assessment |
|---|---|
| A. Separate opt-in executor | **Start here.** Preserve `launch2.sh`, legacy CSV, `pointa`, both legacy/unified stop semantics, SLAM services and current defaults. Distinct activation and ownership avoid accidental `cmd_vel` contention. Use standalone fixed-wing entry as precedent. |
| B. Translate legacy scripts | Consider an offline translator for a documented subset such as source-datum stop waypoints. Preserve profile-specific yaw behavior or require explicit heading metadata. Report unsupported detector/home/SLAM side effects, waits and correction semantics. Avoid automatic runtime translation. |
| C. Move legacy behind adapter | Defer until equivalence fixtures exist for telemetry, queueing, timing and services including correction coordination. Earlier migration risks subtle changes to established experiments and existing Zaca scenarios. |

Use the same registered region and authored route identifiers across legacy stopped, MC continuous fixed heading, MC tangent heading, and FW continuous runs. Treat stop corners, fillet geometry and selected air/ground speed as factors. A stopped traversal of the unrounded rectangle is not the same compiled path as the filleted circuit. For precise same-reference comparisons use the identical compiled geometry and mark whether a stop is inserted at a tangent boundary. Record actual traveled distance and time for normalization. Default to simulator navigation observations with SLAM feedback off. Explicit SLAM feedback experiments must select and label the source; preserve legacy odometry/Robotstate options and record correction events and epochs. Payload mounting changes observation geometry and estimator truth, independently of mission geometry and guidance. [Fixed-wing payload decision](adr/fixed-wing-webots-platform.md) · [Existing odometry feedback contract](history/A3_control_feedback_contract.md)

Record source mission/schema version plus content hash, compiler version and resolved geometry, site/environment registration and terrain versions, execution profile, guidance and heading policy, aircraft/model config, payload pose and sensor calibration, disturbance settings/seeds, SLAM parameters and feedback source. Log reference and actual aircraft and payload trajectories with simulator acquisition time and epoch. Include segment/lap progress, cross-track, commanded/actual speed and altitude, ground course and body-heading errors, limits, command age, mission events, SLAM events and terminal cause. Compare the estimator with registered payload truth, using acquisition timestamps across a validated session/epoch. A timing failure must be distinguishable from a geometric or estimator failure.

## K. Representative design documents

These JSON blocks are proposed authoring artifacts. All horizontal coordinates are in meters relative to the named ENU registration. Examples omit runtime launch, dynamics, payload and disturbance settings by design.

### 1. Legacy-equivalent stopped sequence

Example equivalent geography for `pointa,0,0,40,0`, `pointa,50,50,40,0` and `pointa,0,0,40,0`, with declared home registration. The source executor's readiness and SLAM service side effects remain external. A legacy twist profile with initial ENU yaw zero represents the old zero yaw argument with fixed east heading. Unified rest-to-rest accepts XYZ and has no waypoint-yaw contract.

```json
{
  "schema_version": 1, "id": "stopped-out-and-back",
  "frame": {"registration": "earth-home", "altitude": "home_relative_up"},
  "items": [
    {"id": "start", "type": "waypoint", "enu": [0, 0, 40], "arrival": "stop"},
    {"id": "out", "type": "waypoint", "enu": [50, -50, 40], "arrival": "stop"},
    {"id": "return", "type": "waypoint", "enu": [0, 0, 40], "arrival": "stop"}
  ]
}
```

Proposed profile `mc_stopped` acquires the first point from an airborne spawn or a separate verified takeoff, selects 3 m/s target ground-horizontal, fixed east heading for the legacy twist branch and explicit terminal hover. The reversing leg is possible because there is an intervening stop. A future translation helper cannot assume which legacy branch executed a plan.

### 2–4. Same rounded rectangle, three execution profiles

```json
{
  "schema_version": 1, "id": "earth-rectangle",
  "frame": {"registration": "earth-aerial", "altitude": "world_up"},
  "items": [{
    "id": "loop", "type": "rounded_waypoints", "closed": true, "laps": 2,
    "radius_m": 65, "vertices": [[-120,-100,60],[120,-100,60],[120,100,60],[-120,100,60]]
  }]
}
```

For a closed rounded sequence the compiler starts at the exit tangent of the first vertex, here (-55, -100, 60) eastbound. Each trim is 65 m, leaving straight legs of 110 m and 70 m. One circuit has length $360+130\pi$ m. Enter on that tangent at the profile's declared speed or via an explicit approach with the same end tangent. Use this one source with these separate profile documents.

```json
[
  {
    "profile_version": 1, "id": "mc-fixed", "platform": "multirotor",
    "guidance": "continuous_holonomic", "heading": {"type": "fixed", "heading_deg": 0},
    "speed": {"kind": "ground_horizontal", "target_mps": 4, "max_mps": 4.5},
    "navigation_source": "simulator", "entry": "first_tangent",
    "terminal": "end_simulation", "cancel": "brake_to_hold"
  },
  {
    "profile_version": 1, "id": "mc-forward", "platform": "multirotor",
    "guidance": "continuous_holonomic", "heading": {"type": "path_tangent"},
    "speed": {"kind": "ground_horizontal", "target_mps": 4, "max_mps": 4.5},
    "navigation_source": "simulator", "entry": "first_tangent",
    "terminal": "end_simulation", "cancel": "brake_to_hold"
  },
  {
    "profile_version": 1, "id": "fw-forward", "platform": "fixed_wing",
    "guidance": "continuous_fixed_wing", "heading": {"type": "aircraft_managed"},
    "speed": {"kind": "air_total", "target_mps": 15, "max_mps": 16},
    "navigation_source": "simulator", "entry": "first_tangent",
    "terminal": "end_simulation", "cancel": "end_simulation"
  }
]
```

The FW nominal steady bank on R=65 m is about 19.4°. These are feasibility candidates. Dynamic acceptance still requires roll-in length, tracking clearance and a prevalidated capture. MC `end_simulation` intentionally avoids adding a deceleration tail to one trace only. Any mid-run MC brake-to-hold requires tracking corridor margin.

### 5. Explicit line-and-arc racetrack

```json
{
  "schema_version": 1, "id": "earth-racetrack",
  "frame": {"registration": "earth-aerial", "altitude": "world_up"},
  "items": [{
    "id": "laps", "type": "circuit", "laps": 2,
    "segments": [
      {"id": "south", "type": "line", "from": [-90,-60,60], "to": [90,-60,60]},
      {"id": "east-turn", "type": "arc", "center_xy": [90,0], "radius_m": 60, "start_deg": -90, "sweep_deg": 180, "z_m": [60,60]},
      {"id": "north", "type": "line", "from": [90,60,60], "to": [-90,60,60]},
      {"id": "west-turn", "type": "arc", "center_xy": [-90,0], "radius_m": 60, "start_deg": 90, "sweep_deg": 180, "z_m": [60,60]}
    ]
  }]
}
```

Use the FW profile above, airborne at the first tangent. The arcs finish tangent to the adjoining lines, and the last arc restores the eastbound entry. One lap is $360+120\pi$ m. Radius 60 m implies approximately 21° nominal calm bank at 15 m/s.

### 6–7. Orbit followed by hover, and explicit fixed-wing rejection

```json
{
  "schema_version": 1, "id": "orbit-and-inspect",
  "frame": {"registration": "earth-aerial", "altitude": "world_up"},
  "items": [
    {"id": "survey", "type": "orbit", "center_xy": [0,0], "radius_m": 55, "start_deg": -90, "direction": "ccw", "laps": 1, "z_m": 60},
    {"id": "exit", "type": "line", "from": [0,-55,60], "to": [25,-55,60]},
    {"id": "inspect", "type": "hover", "at": [25,-55,60], "seconds": 8}
  ]
}
```

The MC profile uses first-tangent entry at (0, -55, 60), nominal 4 m/s ground-horizontal and tangent heading. It brakes on the 25 m exit line and starts the hover timer after position and speed settle. Profile terminal is explicit continued hold. Base stopping-distance estimate at 0.55 m/s² is 14.5 m before jerk and latency; the available distance needs validation. Selecting `fw-forward` yields `unsupported_capability` at `items[2]` (`inspect`, hover). It must never translate that hover into another orbit.

### 8. Deferred VTOL design shape

```json
{
  "schema_version": 1, "id": "deferred-vtol-example",
  "frame": {"registration": "registered-vtol-test-site", "altitude": "world_up"},
  "items": [
    {"id": "lift", "type": "vertical_takeoff", "from": [-180,0,15], "to": [-180,0,60]},
    {"id": "transition-out", "type": "vtol_transition", "to_mode": "forward", "from": [-180,0,60], "to": [-100,0,60]},
    {"id": "forward-leg", "type": "line", "from": [-100,0,60], "to": [100,0,60]},
    {"id": "transition-in", "type": "vtol_transition", "to_mode": "hover", "from": [100,0,60], "to": [180,0,60]},
    {"id": "land", "type": "vertical_land", "from": [180,0,60], "to": [180,0,15]}
  ]
}
```

A future VTOL profile would declare surveyed pads at (z=15) m, start in hover mode, define a 15 m/s air-total forward demand and explicit transition guards within each 80 m corridor, and finish only after touchdown. These positions illustrate compatible interfaces, not verified transition distances or a V1 capability.

## Roadmap, gates and open questions

| Slice | Scope and exit gate |
|---|---|
| **MISSION-A1** | Pure JSON mission/profile loader, structural/semantic diagnostics and explicit capability checks. Validate the versioned authoring examples and reject incompatible legacy/fixed-wing inputs without flight or world imports. |
| **MISSION-A2** | Compile line, arc, orbit and rounded closed polyline. Test projection, tangent and altitude seams, clearance input contract and stable progress/lap state on deterministic fixtures, including a crossing. |
| **MISSION-A3 / FW-A2b coordination** | One calm fixed-wing follower consuming the common path. Start with capture, straight, left/right arc and racetrack. Use FW-A2a's dedicated adapter and test clearances, course signs, roll anticipation, terminal policy and read-back. Coordinate this slice with FW-A2b so there is one path follower and geometry implementation. |
| **MISSION-A4a → A4b if needed** | First put an exclusive velocity+yaw-rate MC adapter through rise/hold/start, a flat tangent route and cancel/stale-source tests. Measure command age and tracking at normal and accelerated pacing. If B fails against agreed tracking/repeatability targets, use the opt-in sampled ENU reference source feeding the existing unified cascade. Compare against unmodified legacy and current stop-to-stop modes. |
| **MISSION-A5** | Validate fixed and tangent heading on identical MC geometry, then velocity-alignment preference if measured lateral motion warrants it. Add stationary heading actions only once bounded yaw and position hold are demonstrated. |
| **MISSION-A6** | Add explicit mission/profile/environment launch composition via existing separate platform entry points. Keep CSV commands and launch defaults. Test mode ownership, cancellation, completion versus simulator exit, and backward compatibility when touching shared infrastructure. |
| **MISSION-A7** | Comparative stopped/continuous, fixed/tangent and fixed-wing runs with predeclared experiment factors. Add patterns such as corridor scan and lawnmower only after turn-space and terrain checks prove reusable geometry. |

**MISSION-A1 files and public surface.** Propose `src/webot_package/webot_package/mission_contract.py` for immutable `Mission`, `ExecutionProfile`, `Capabilities` and `Diagnostic` plus `load_mission(path)`, `load_profile(path)` and `validate_semantics(mission, profile, capabilities) -> tuple[Diagnostic, ...]`. Put proposed documentation and syntax in `docs/contracts/aerial-mission-v1.md`, two valid canonical examples in `docs/contracts/examples/earth-rectangle.mission.json` and `docs/contracts/examples/fw-forward.profile.json`, and focused tests in `src/webot_package/test/test_mission_contract.py`. Use existing package source for standalone runs and no dependency beyond stdlib. Loader errors carry stable code and field path. Capability diagnostics also identify item type, ID and required capability. The capability record describes actions and heading/speed/lifecycle modes supplied by the intended executor. The caller selects it explicitly.

A1 recognizes stop/fly-through waypoints, line, arc, orbit, explicit circuits, rounded waypoint groups, finite laps and explicit MC hover. It describes fixed, tangent and aircraft-managed heading; reserve explicit and look-at heading until implementation, reporting recognizable deferred types. Use numeric ENU coordinates, named registration, world/home datum and typed profile speed. Defer in-file speed overrides/altitude knots beyond endpoint height, full VTOL/vertical actions, generic repeats/branching, legacy translation, collision checks, path compilation and flight execution. The JSON examples above distinguish this accepted initial vocabulary from later action and runtime profiles. A1 structural acceptance establishes authoring validity. Tangent joins, physical turning radius and terminal paths are separate gates.

**A1 acceptance.** Parse the same mission under two compatible profiles and preserve identical normalized mission content. Check finite units, parse determinism, stable error ordering, duplicate JSON keys/IDs, unknown versions/fields/types, negative lengths or timing, invalid lap counts, unsupported speed kind and heading, and target/max inconsistencies. Confirm the stopped sequence is MC-compatible, the rounded rectangle is accepted for both declared capabilities, the orbit/hover example is rejected for FW with the documented item ID/path, and deferred VTOL produces an actionable error. Reject fixed-wing stationary terminal policy and missing terminal action where applicable. Demonstrate stdout/file parse examples through focused tests. No legacy launcher or plan is loaded, rewritten or selected implicitly.

**Fixed-wing roadmap interaction.** FW-A3 extends the guidance input with wind and derives air-to-ground feasibility; the nominal route definition stays fixed. FW-A4 attaches rigid or stabilized payload independently of guidance. FW-A5 supplies time-aligned camera, beam, payload attitude and registered payload truth so mission events and observation windows can be compared exactly. FW-A6 uses repeatable LocalSLAM baselines with feedback off by default and a documented moving start. FW-A7 uses completed, validated loops and overlap geometry for GlobalSLAM, with explicit writeback and navigation feedback policy when investigated. MISSION-A1 and geometry can progress without sensor changes. [Fixed-wing roadmap](vslam-fw-a0-audit.md) · [Estimator timing ADR](adr/localslam-timestamp-driven-estimator.md)

**Open risks and decisions.** MC external `Twist` has no ingress watchdog. A run-level timeout is insufficient if the sender itself disappears while the driver retains its last command; prove an independent timeout or an in-process, simulation-tick-owned source before relying on midflight fault handling. Verify yaw polarity and tracking delay on the installed driver, especially with spawn-relative legacy yaw and ROS acquisition age. Choose lookahead and acceptance tolerances from dynamic tests; neither nominal radius nor a bounded command guarantees exact path tracking. Revisit the choice of explicit curvature ramps if the tracked turn footprint exceeds the declared tube. Numeric examples are calm analytical fixtures and were not flown in A0. External findings are specific to the linked protocol and documentation versions. No autopilot, VTOL or SLAM runtime capability was verified in this slice.

**GO for MISSION-A1.** The code evidence supports an isolated parser and capability contract. Approval here covers that slice only. A2 and later must pass their own geometry, ownership and runtime gates.

## Files delivered

- Created `docs/vslam-mission-a0-audit.md`.
- Created `docs/adr/unified-aerial-mission-architecture.md`.
