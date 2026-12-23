# ADR — Unified aerial mission architecture

**Status:** Accepted for design · MISSION-A0  
**Scope:** Simulation mission authoring, path geometry and platform-specific execution  
**Project:** VSLAM-drone  
**Evidence:** [MISSION-A0 audit, design examples and roadmap](../evidence/vslam-mission-a0-audit.md)  
**Related:** [Fixed-wing Webots platform ADR](fixed-wing-webots-platform.md) · [LocalSLAM timing ADR](localslam-timestamp-driven-estimator.md)

## Context

The current multirotor CSV executor dispatches blocking `pointa` legs. Both its velocity-based branch and its acknowledged unified trajectory branch deliberately settle before the next leg. The driver can already track body velocity and yaw rate, and its unified controller can track internally sampled ENU position, velocity and acceleration. The standalone fixed-wing simulator accepts airspeed, wind-axis bank and flight-path commands and requires a feasible continuation in flight. Comparative SLAM experiments need common route intent, explicit execution choices and reproducible event timing.

MAVLink separates sequence and command definitions from vehicle execution. QGroundControl separates authored complex patterns from generated items. ArduPilot and PX4 illustrate why stop/round behavior, available commands, and clearance depend on the vehicle and adjacent items. [MAVLink mission protocol](https://mavlink.io/en/services/mission.html) · [QGroundControl plan format](https://docs.qgroundcontrol.com/master/en/qgc-dev-guide/file_formats/plan.html) · [ArduPilot AUTO](https://ardupilot.org/copter/docs/auto-mode.html) · [PX4 v1.16 fixed-wing mission](https://docs.px4.io/v1.16/en/flight_modes_fw/mission)

## Decision

- Adopt a versioned declarative JSON mission and a separate execution profile. Share geometry, typed semantics, validation and event diagnostics. Keep aircraft, environment, mission, navigation/heading profile, payload, disturbance and SLAM settings independently selectable where compatible. Keep ROS parameter YAML intact.
- Use registered ENU routes with explicit world/home altitude datum, typed air/ground speed and explicit stop, through, rounded and orbit semantics. Use horizontal arc-length line/arc geometry with tangent joins and bounded acquisition/projection. Compile rounded groups and later survey patterns. Keep stationary actions outside path-distance semantics.
- Validate schema and capabilities first, geometry and environment next, and platform dynamic feasibility independently. Reject unsupported semantics with item-level diagnostics. Any future opt-in adjustment is deterministic and recorded. Treat finite roll, tilt, jerk and yaw response as part of the feasible trajectory.
- Retain platform-specific guidance and low-level dynamics. Fixed wing consumes the common path through the existing model command surface. Multirotor first gets an opt-in continuous velocity/yaw adapter with exclusive command ownership and timing validation. Reuse the unified cascade through a new reference source if required by measured performance. Leave both existing `pointa` paths available.
- Start forward-oriented multirotor experiments with path-tangent heading over holonomic tracking. Preserve lateral correction and inward roll. Evaluate any extra lateral-velocity preference separately. Hover and rotation require explicit stationary semantics and capabilities.
- Require an explicit lifecycle for entry, progress, action completion, cancellation and terminal behavior. Distinguish mission success from simulator exit. Fixed-wing completion or cancellation needs a feasible airborne continuation or an explicit simulator stop at a valid state. Reserve VTOL mode-dependent capabilities and explicit transitions for a later implementation.
- Default new controlled experiments to simulator navigation observations and explicit SLAM feedback opt-in. Preserve the independent sensor payload and existing LocalSLAM/GlobalSLAM interfaces. Align estimator comparisons with payload truth on acquisition time and epoch.

## Alternatives considered

| Alternative | Disposition |
|---|---|
| Drive both platforms through current waypoint service or a common controller | Preserve the existing stop semantics and provide platform-specific continuous execution. |
| Stream hold setpoints as the production continuous interface | Retain for diagnostics. Existing messages cancel active trajectories, lack feedforward and carry no timing contract. |
| Replace CSV now or translate automatically | Defer. Add an opt-in executor and consider an offline converter only after equivalence evidence. |
| Require clothoids or splines for the first compiler | Start with tangent line/arc and controlled anticipation. Add continuous-curvature primitives when tracking evidence justifies them. |
| Implement a MAVLink or VTOL framework | Defer. Borrow typed plan concepts and keep interoperability and flight-mode frameworks outside the first slices. |

### Native multirotor mixed-action lifecycle

A6b selects a native velocity lifecycle when the compiler emits stationary boundaries alongside moving blocks. Native simulation ticks own transitions, using the existing path follower, vector slew and physical command source. A stop-aware speed envelope clears cruise trim and tapers speed before the boundary. The executor closes horizontal position error against the authored point and gates completion on a continuous stationary dwell. Hover starts after settling, requires consecutive valid simulation time and has a bounded recovery window. Source identities, block-local progress, total moving progress and lap events remain distinct from stationary elapsed time.

Fixed heading remains absolute. Tangent heading holds arrival orientation with geometric yaw feedforward disabled at the boundary. After the stationary actions, the native yaw loop prepares the directed entry tangent before moving. Resumption resets block-local projection, lap and trim state while preserving the simulator, aircraft and command owner. Single-block guidance and terminal behavior retain their original path. Fixed-wing and unified-reference velocity selection retain explicit capability rejection for these stationary actions. [MISSION-A6b evidence](../evidence/vslam-mission-a6b/REPORT.md)

In the native multirotor velocity path, use the resolved horizontal tilt bound for measured-attitude collective compensation. The conservative configuration retains 12°. The `mc-continuous` configuration applies its resolved 25° bound to both attitude authority and collective compensation. A6b.2 passed all nine mixed-action fixtures under the corrected configuration. [A6b.2 configuration and closure evidence](../evidence/vslam-mission-a6b2/REPORT.md)

### Native multirotor full flight

The common runner is authoritative for new experiments. A8b enables an authored initial `vertical_takeoff` and final `vertical_land` in the native velocity executor on the canonical Earth world. The native tick owner verifies the grounded state before arming, reuses the velocity startup climb and mixed airborne phases, then descends from a settled approach using the driver's existing landing-mode vertical integration and actuation. Touchdown acceptance requires sustained physical contact and low speed near the authored reference-point datum with motors disarmed. The physics loop retains ownership through touchdown and records the final sample before the runner drains the existing payload bridge. No legacy mission service or TXT sequencing participates in this path.

Airborne-only inputs and timed unified-reference and fixed-wing execution preserve their previous behavior. Legacy execution remains available for historical compatibility. A8c retains the Earth pad and adds the explicitly registered Zaca entrance pad. [A8b validation](../evidence/vslam-mission-a8b/REPORT.md)

### Registered environments and SLAM benchmark policy

Native velocity selects the canonical Earth world or the ported Zaca world through versioned site settings. Each world retains its own ENU registration, footprint and margins, world-up cruise envelope, spawn and pad/contact datum. The same actuator and grounded-state policy apply at both sites. Timed unified-reference and fixed-wing site scopes are unchanged.

For aerial SLAM benchmarks, prefer continuous tangent-connected lines and arcs, tangent heading, and established straight cruise before initialization. Fixed-heading, stops and hover remain supported experiment choices. The [A8c Zaca fixture](../evidence/vslam-mission-a8c/zaca-rounded-benchmark.mission.json) reserves 105 m of straight preparation before its first scoring turn. Estimator-event mapping and scored acquisition belong to A8d.

### Common experiment result layer

A6c reads native mission telemetry and resolved manifests offline, using source-specific adapters and the versioned common result contract. State, reference and progression preserve their source semantics. Lifecycle and terminal evidence describe the native run, including partial actions and data gaps. Common metrics and candidate intervals support later experiment analysis without selecting an estimator readiness policy. The native launchers, telemetry and command sources remain authoritative. [Result contract](../contracts/aerial-experiment-result-v1.md) · [A6c validation](../evidence/vslam-mission-a6c/REPORT.md)

### Calm-condition baseline and core mission closure

A7 closes the core unified aerial mission work with matched straight, rectangle, racetrack and R65 orbital geometry across the physical multirotor heading policies and the kinematic fixed wing. The validated baseline includes fixed-wing 10–25 m/s straight flight, common-radius turning, inclined flight and the multirotor's separate stationary-action envelope. Offline A6c results support aircraft-origin translation and SO(3) rotation characterization at explicitly bounded simulation intervals. The baseline retains model and physical-observation provenance. It provides no payload transform, environmental disturbance response or estimator performance claim. [A7 comparative validation and decision](../evidence/vslam-mission-a7/REPORT.md)

## Validation and limitations

MISSION-A6a provides a source-tree `mission_runner` entry point. It dispatches explicitly to the existing fixed-wing, multirotor velocity, or multirotor unified-reference launcher in the same process. The V1 profile determines aircraft platform and an executor option distinguishes the two multirotor paths. Each native launcher keeps its own preflight, world staging, flight loop and signal handling.

Versioned named execution configurations are separate from mission, profile and environment. Native defaults remain the fallbacks. The opt-in continuous multirotor configuration enables the tested E3 authority and 1.30 m/s² reference slew, requires the authored 7 m/s internal ceiling, and selects geometric yaw-rate feedforward only for a declared tangent heading. The actual mission speed remains capped at 5 m/s for that executor. Unified-reference tracking remains independently selectable with fixed heading and its previously demonstrated limits. The fixed-wing default reuses FW-A1 parameters and exposes the existing explicit aircraft override. Conflicts fail preflight.

Environment selection uses each native launcher's audited list. Multirotor currently uses the original Earth scene; fixed wing also supports its audited probe and extended scenes. Dry-run returns resolved native preflight and a planned dispatch without starting Webots. Live runs retain their native telemetry and add a separate reproducibility manifest with input identities and hashes, resolved configuration, invocation and process status. Dedicated entry points, legacy ROS workflows and default behavior are preserved. Common lifecycle and result harmonization remains A6c work. [MISSION-A6a evidence](../evidence/vslam-mission-a6a/REPORT.md)

MISSION-A5 validated opt-in `path_tangent` heading for the native multirotor velocity executor on the A4e experimental envelope. Use the tangent at committed path progress with wrapped yaw feedback and finite-difference heading-rate feedforward, bounded by the existing yaw-rate command limit. Freeze the last tangent through braking and terminal hold. Feedback alone missed the R30 heading and horizontal velocity-alignment thresholds. The combined law met those thresholds while retaining lateral correction and the original translational guidance. This supports forward-oriented SLAM experiments through the existing holonomic executor. Fixed heading remains available and the unified executor retains fixed heading. The tested envelope uses simulator navigation, fixed environmental conditions and routes no tighter than R30 at 5 m/s. [MISSION-A5 evidence](../evidence/vslam-mission-a5/REPORT.md)

MISSION-A1 adds only parser/capability semantics and deterministic unit cases. Geometry tests then verify tangent joins, projection, laps and bounded capture. FW runtime trials verify sign, bank response, clearance and pose synchronization. MC trials verify single-source ownership, command age and watchdog behavior, translation/heading error, braking and startup across existing and opt-in modes. Preserve existing workflows and run focused multirotor regressions whenever shared files change. Compare SLAM after sensor timing and payload truth are validated. No runtime performance claim follows from this static decision.
