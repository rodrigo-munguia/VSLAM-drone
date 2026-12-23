# ADR · Fixed-wing wind and turbulence

**Status:** FW-A3 closed with Outcome B. GO for FW-A4 within the demonstrated operating envelope.

The [A7 baseline](../evidence/vslam-mission-a7/REPORT.md) established repeatable calm aircraft-origin motion for a kinematic fixed wing. Extend that model one experimentally separable step at a time. Preserve the separate multirotor platform and the resolved geographical environment, mission and result contracts. The [mathematical contract](../contracts/fixed-wing-disturbance-model-v1.md) specifies the proposed state and numerical semantics.

## Decision

- Start with constant horizontal ENU wind and air-relative FW-A1 dynamics. Add wind once at geographical position propagation. Hold authored airspeed and keep pose derived from the air-relative attitude.
- Retain ground projection, corridor, directed gates and existing bank response. Apply a wind-triangle inverse and air-course-rate feedforward with explicit perfect constant-wind knowledge. Preserve a feedback-only ablation. Revisit nonlinear guidance if bounded tracking tests show a specific need.
- Add reproducible raised-cosine gusts and componentwise stationary temporal Ornstein–Uhlenbeck forcing in A3c. Own an environmental lattice independent of aircraft timestep. Commit no stochastic state on a rejected candidate. Keep direct advection as a response ablation.
- Use the FW-A3c bounded phenomenological response with explicit air/ground velocity bookkeeping. Require evidence before assigning coupling gains or using attitude response as research truth. Defer Dryden/von Kármán calibration, spatial fields, aerodynamic derivatives and full six-degree-of-freedom dynamics.
- Separate environment disturbance, aircraft response, guidance settings and authored mission. A calm/disabled default preserves the existing production behavior. A disturbance file will not enable disturbance processing on an unrelated platform.
- Reject unreachable forward track, insufficient reserve, unsafe realized envelope and persistent loss of progress with explicit causes. Retain the last valid pose. Keep aerodynamic load checks air-relative and distinguish control limits from future physical state limits.
- Environmental truth and guidance estimates are distinct. Defer estimated wind or estimator feedback. The same committed aircraft pose can later feed rigid and stabilized complete sensory payloads. Payload mechanics and sensor models are outside this decision.

The reduced-order stochastic model is a controlled experimental input. The quantitative bounds are not aircraft ratings. The analytical screen is steady and does not validate acquisition, time-varying response or disturbance dynamics. [FW-A3a evidence](../evidence/vslam-fw-a3a/REPORT.md)

## FW-A3b implementation and roadmap

The dedicated fixed-wing launcher and unified launcher accept `--disturbance NAME_OR_JSON` independently of the mission, aircraft and Earth environment. Named cases include W0–W3 with winds toward east; northbound headwind and tailwind cases are separate inputs. The launcher stages exact disturbance bytes and records the hash and resolved ENU vector in the manifest. Disabled and explicit-zero disturbance preserve the calm native trace. Nonzero wind applies only to level fixed-wing missions with wind magnitude below the requested airspeed. The wind branch uses air-relative FW-A1 response and attitude, midpoint ground propagation, the wind triangle at entry, geographical pursuit with a wind-consistent course-rate conversion, and perfect simulator wind knowledge. Native realized loads remain airspeed-based. [Runtime validation](../evidence/vslam-fw-a3b/REPORT.md)

The research target is plausible and reproducible aircraft-origin motion for future sensor generation and visual SLAM evaluation. The implemented kinematic model supplies a controlled mean-wind baseline. It does not identify aerodynamic gust response, high-frequency attitude motion or field-realistic estimator inputs.

- **FW-A3c** combines smooth finite-duration gusts, seeded correlated turbulence and a bounded lightweight phenomenological aircraft response, with continuous pose and explicit limitations.
- **FW-A3d** validates a focused set of disturbed-motion runs against the A7 calm baseline.
- **FW-A4** adds an independent rigid or stabilized sensory payload assembly with fixed internal camera, AHRS and rangefinder transforms.
- **FW-A5** adds coherent sensor generation and synchronized ground truth from the actual payload pose.

## FW-A3c implementation

V2 environmental profiles add raised-cosine gusts and time-indexed Gaussian forcing. Fixed-wing response is a separately selectable V1 resource. The default uses bounded, rate-limited first-order advection, bank and flight-path biases. Direct advection remains selectable for the same-seed ablation. Guidance receives only mean wind. Native diagnostics preserve raw forcing, effective advection, realized air and ground velocities, envelope results and the midpoint velocity used for the committed position step. A3b calm and constant-wind traces remain unchanged. [A3c evidence and limits](../evidence/vslam-fw-a3c/REPORT.md)

The response is an experimental source of continuous, bounded aircraft-origin motion. It has no identified aerodynamic coefficients or calibrated sensor semantics. FW-A3d should compare the disturbed-motion envelope with A7 before payload work.

## FW-A3 closure

FW-A3d-lite sustained the default fixed-wing response at 15 m/s for 59.864 s over an 850 m straight route under the moderate profile, seed 42. The flight retained 42.864 s of post-transient turbulence, meaningful translational and rotational excitation and consistent pose and velocity. The named and custom configuration interface, seed override, response selection and dry-run were exercised without changing route, aircraft configuration or terrain. A3c demonstrated byte-identical native replay with identical effective inputs and runtime and byte-identical calm and constant-wind compatibility.

Outcome B documents the operating limits. Seed 42 at a 10 m/s command starts below the modeled actual airspeed floor with both moderate and light profiles. At 25 m/s with moderate forcing, the first rejected endpoint exceeded the actual airspeed ceiling at 0.760 s while the prior pose remained committed. Interior 12 and 24 m/s moderate replays completed in the model. The 15 m/s moderate straight and R65 rectangle completed in Webots. The demanding R65 case remains outside the existing bank-reserve screen. These results apply to the demonstrated route, speed and forcing combinations. [FW-A3d-lite report](../evidence/vslam-fw-a3d/REPORT.md)

The response is phenomenological and uncalibrated against real aircraft. The time-indexed turbulence is spatially uniform. The verified aircraft-origin pose is suitable for developing synthetic sensor generation. Derived kinematic acceleration requires separate validation for IMU use. Actual sensor and estimator behavior remain open.

Proceed to FW-A4 with an independent payload containing a monocular camera, AHRS and laser rangefinder. Both mounting modes must preserve fixed internal sensor transformations and derive observations from one coherent actual payload pose. A rigid mount follows the aircraft, while the stabilized mount varies the aircraft-to-payload transform. Keep payload architecture suitable for eventual reuse across fixed-wing and multirotor.
