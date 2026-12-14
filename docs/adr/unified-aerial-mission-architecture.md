# ADR — Unified aerial mission architecture

**Status:** Accepted for design · MISSION-A0  
**Scope:** Simulation mission authoring, path geometry and platform-specific execution  
**Project:** VSLAM-drone  
**Evidence:** [MISSION-A0 audit, design examples and roadmap](../vslam-mission-a0-audit.md)  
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

## Validation and limitations

MISSION-A5 validated opt-in `path_tangent` heading for the native multirotor velocity executor on the A4e experimental envelope. Use the tangent at committed path progress with wrapped yaw feedback and finite-difference heading-rate feedforward, bounded by the existing yaw-rate command limit. Freeze the last tangent through braking and terminal hold. Feedback alone missed the R30 heading and horizontal velocity-alignment thresholds. The combined law met those thresholds while retaining lateral correction and the original translational guidance. This supports forward-oriented SLAM experiments through the existing holonomic executor. Fixed heading remains available and the unified executor retains fixed heading. The tested envelope uses simulator navigation, fixed environmental conditions and routes no tighter than R30 at 5 m/s. [MISSION-A5 evidence](../vslam-mission-a5/REPORT.md)

MISSION-A1 adds only parser/capability semantics and deterministic unit cases. Geometry tests then verify tangent joins, projection, laps and bounded capture. FW runtime trials verify sign, bank response, clearance and pose synchronization. MC trials verify single-source ownership, command age and watchdog behavior, translation/heading error, braking and startup across existing and opt-in modes. Preserve existing workflows and run focused multirotor regressions whenever shared files change. Compare SLAM after sensor timing and payload truth are validated. No runtime performance claim follows from this static decision.
