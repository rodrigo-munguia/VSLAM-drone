# ADR — Standalone kinematic fixed-wing platform in Webots

**Status:** Accepted for design · 2026-12-12  
**Scope:** Fixed-wing simulation, payload observations and estimator integration  
**Project:** VSLAM-drone  
**Evidence:** [VSLAM-FW-A0 audit, mathematical contract and roadmap](../evidence/vslam-fw-a0-audit.md)  
**Base revision:** ab5630d plus the audited working tree

## Context

SLAM research needs sustained forward motion, banked turns, climbs, and realistic changes in sensor viewpoint. Current Webots experiments are built around a Mavic multirotor, rotor control, and point-to-point mission execution. An independent fixed-wing model gives experiments control over motion, wind and stabilization while preserving the production estimator interfaces.

## Decision

- Build a Webots-independent, deterministic mathematical aircraft core with a positive airspeed envelope, coordinated turns, bounded response and airborne initialization. Model wind through air-to-ground velocity composition and controlled disturbance inputs. Use continuous path progress and feasible curvature in the fixed-wing mission layer.
- Use an additive fixed-wing launch, aircraft PROTO and Supervisor pose adapter. Use native Webots rendering and a native beam return. Derive motion-related measurements from integrated state when installed Webots device semantics do not match prescribed motion.
- Mount the camera, beam sensor and AHRS on one independent payload with fixed relative extrinsics. Carry the barometer on the assembly and reference altitude to the payload origin. Support rigid, ideal leveling and limited two-axis leveling. The body-to-payload transform may vary. Publish actual payload attitude and co-located observations to LocalSLAM through existing standard interfaces. SLAM has no gimbal or airframe state input.
- Keep separate aircraft, payload and camera truth and publish synchronized estimator-reference truth for the payload. Log realized wind and gimbal state. Follow existing session, epoch and clock contracts. Use the payload origin for optional velocity and external XY observations.
- Keep quadrotor worlds, launch behavior, mission control, and LocalSLAM/GlobalSLAM algorithms compatible through separate integration. Use standalone Mode 1 first and validate Mode 0 and temporary Mode 2 aiding subsequently.

### Platform modularity

- Keep aircraft dynamics, guidance, mission execution and platform-specific configuration isolated. Fixed-wing settings apply only after explicit fixed-wing selection. Preserve the existing multirotor default, launch commands, configurations and behavior.
- Support explicit selection of either platform at launch. Keep aircraft and environment selection independent where feasible, and keep payload mounting and sensor configuration independent of aircraft selection. Reuse environment assets and standard SLAM observation contracts.
- Keep aircraft-type branching out of production LocalSLAM and GlobalSLAM. Introduce shared abstractions only when a concrete integration need warrants them. A shared base class, registry or platform framework is premature.
- Run focused multirotor regression checks whenever a future slice touches shared launch or simulation infrastructure. Cover the default workflow and existing commands/configurations as well as explicit multirotor selection once that option exists.
- FW-A1 delivers the standalone model. FW-A2 will design and implement explicit platform selection and launch integration.

## Alternatives considered

| Alternative | Disposition |
|---|---|
| Extend the Mavic driver or generalize the quadrotor mission stack | Separate platform entry points avoid coupling to motor mixing, hover and settle semantics. A shared abstraction can be evaluated later if both platforms need it. |
| Full aerodynamic physics, autopilot or external flight-dynamics library | Deferred. Flight envelope, sensors and trajectory repeatability are the present research objectives. |
| Body attitude to SLAM with time-varying camera extrinsics | Use the fixed-extrinsic payload contract already supported by the production projection model. |
| Free three-axis cancellation of body rotation | Use physical outer-roll and inner-pitch joints, with yaw determined by the realized transform. |
| Native inertial channels as truth | Model-derived values provide a reference for testing the installed Webots behavior before choosing channels. |

## Consequences and limitations

The core is suitable for controlled synthetic trajectories within a declared flight envelope. Stall protection, trim and disturbances require real-flight calibration for airframe-specific claims. The scalar beam path assumes a camera-axis-equivalent return and a local horizontal terrain approximation. At fixed-wing speeds, frame/range age and zero-velocity estimator initialization are material experiment risks. Zaca requires terrain, texture and clearance verification before large-scale use.

## Validation strategy

FW-A1 is approved for a standard-library core and deterministic analytic tests. Gate Webots integration on pose readback, sampling phase and coordinate fixtures. Gate sensor experiments on constant extrinsics and payload lever-arm tests, camera/laser alignment and same-epoch registered truth. Then demonstrate moving-start LocalSLAM, followed by large-scene GlobalSLAM revisits without flight feedback. The audit specifies file proposals and exit criteria for FW-A1 through FW-A7.
