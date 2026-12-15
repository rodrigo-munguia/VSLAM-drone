# VSLAM-MISSION-A7 · Calm-condition comparative aircraft motion

**Outcome A. Core unified aerial mission development is closed. GO for FW-A3.** The physical multirotor with fixed and tangent heading and the kinematic fixed-wing aircraft completed the common straight, rectangle, racetrack and R65 orbit at their declared speeds. The fixed wing completed its 10–25 m/s straight sweep, and all tested fresh flights passed the applicable existing acceptance checks. The aircraft-origin trajectories and rotations are characterized for future payload experiments. The results make no claim about estimator readiness or performance.

[Measurement plan](ACCEPTANCE.md) · [Experiment ledger](experiment-ledger.json) · [Machine-readable motion statistics](motion-summary.json) · [Reproduction script](reproduce.sh)

## Evidence and campaign

The ledger binds each analyzed run to its native log and digest, input digests, frame and environment, profile and heading policy, resolved settings, measurement windows, outcome and motion-analysis version. Native logs and manifests remain in the runtime directories. The historical source revisions and some direct-launch manifest details were unavailable. In those cases the ledger preserves the verified native metadata and flags missing provenance. The workspace HEAD at analysis was `e90ca72` with local changes. That HEAD alone does not identify a historic simulator build.

| Evidence reused | Gap filled with fresh Webots runs |
|---|---|
| Corrected A6b.2 fixed and tangent R65 rounded rectangles and right R30 tangent orbit | Both corrected northbound 5 m/s heading policies; left R30 in both policies and right R30 fixed heading |
| A6a fixed-wing rectangle at 15 m/s, with dedicated and unified-launcher repeat logs | Same northbound route for fixed-wing 10, 15, 20 and 25 m/s; common R65 at 15 and 20 m/s |
| A6c fixed-wing climb/descent log in the documented extended Earth world | Canonical racetrack for all three behaviors; high-speed R160 at 25 m/s in its previously audited world |
| Corrected mixed resume and exact repeat, plus multiple actions and tangent out-and-back | Common R65 orbit for both 5 m/s multirotor policies |

There are **17 fresh flights and nine historical inputs** in the ledger, including the historical mixed repeat. All common comparisons use the same mission bytes and Earth registration for the compared aircraft. The straight is the existing 210 m northbound route at 45 m world-up. The rectangle and racetrack retain their authored two laps. The R65 orbit uses the original one-lap geometry and 45 m altitude. R160 and the inclined case use the existing extended terrain; those are separate speed or altitude comparisons. The 10 m/s profile adds one V1 fixture without changing the fixed-wing command envelope. No terrain, physics, controller, source ownership or launch settings were changed. Fresh results use the corrected `mc-continuous` where applicable. Earlier pre-correction multirotor altitude telemetry is excluded from the current baseline.

The A4e/A5 settled and composite acceptance windows and A3b fixed-wing XTE, altitude, envelope, pose/clock and progression criteria were applied before interpreting motion distributions. Every applicable run passed. The new independent reserve check reconstructs a conservative bound on combined target tilt from norm-limited native acceleration demand. For a fixed acceleration magnitude the independent roll/pitch atan mapping has its largest combined tilt when both body-axis components are equal. Native mode, path, heading and terminal evidence were preserved. The earlier A6b.2 mixed-action acceptance remains the flight gate for the historical stationary missions. The A7 mixed descriptive statistics do not replace it.

## Motion state and methods

| Quantity | Physical multirotor | Fixed wing |
|---|---|---|
| Position and orientation | Native GPS position and IMU Euler attitude, normalized to FLU-to-ENU quaternion | Supervisor-committed ENU pose and verified rotation matrix |
| Velocity and speed | GPS ENU velocity, ground-horizontal mission speed | Time-aligned kinematic ENU velocity and true airspeed, air-total mission speed |
| Model-specific values | No modeled airspeed, wind-axis bank or calibrated aerodynamic coefficients in A7 | Native model flight-path angle, alpha, wind-axis bank, stall ratio, effective load and limits |
| Rates | Derived ENU translational acceleration and relative-rotation body rate. Logged gyro Z is shown only as a separate native channel. | Same derived pose/velocity methods, plus native model rates where available |
| Missing for either platform | Payload pose, calibrated specific force, sensor exposure/timing, real wind response and estimator observations | Same |

The A6c frame and sampling semantics are retained. The adapter extension exposes only existing reference-headroom and authority-request values, and existing fixed-wing motion diagnostics. Each phase uses the actual simulator time. The regular native step is 8 ms. Differences stay within a contiguous valid run with a maximum accepted gap of 12 ms and consecutive tick IDs where available. Timestamp reversals, invalid pose/velocity or gaps split a run. Position and velocity stay unchanged. Translational derivatives use the derivative of the quadratic through the previous, current and following velocity samples, evaluated at the central timestamp. This supports unequal spacing. Boundary derivatives are unavailable. Longitudinal and lateral acceleration use the actual horizontal travel direction above 2 m/s. Actual curvature is signed lateral acceleration divided by horizontal speed squared. Radius from curvature is suppressed below 0.002 inverse metres. For circles the distance to the authored center supplies an independent radius measure.

Angular velocity uses the shortest quaternion relative rotation equivalent to `R_kᵀ R_(k+1)`, converted to a rotation vector and divided by its actual interval. The reported vector is body-resolved in the interval's initial FLU axes at the interval midpoint. The log map uses a linearized scale near zero and canonicalizes the relative quaternion sign, including direction across the ±180° seam. It is a finite-interval estimate. Stored body gyro Z is compared separately using the native gyro measurement and observation time. The left/right R30 tangent comparisons gave mean reconstructed body-Z minus gyro-Z of about **+0.050/−0.050°/s**. This does not establish a general gyroscope transfer function or independent calibration of all three axes. Angular acceleration is exploratory. Interval rates are rotated to ENU and differenced at their midpoints so that the derivative does not compare unlike body bases.

The main translational stencil spans two native intervals, normally **16 ms**. The sensitivity stencil spans ten, normally **80 ms**. For example, tangent straight launch horizontal acceleration RMS was **0.80735 m/s²** on the short stencil and **0.80724 m/s²** on the wider one. Rectangle tangent line-to-arc horizontal acceleration p95 was **0.47029** and **0.47017 m/s²** respectively. The rotational sensitivity field uses an 80 ms relative rotation in place of the primary 8 ms adjacent-pose estimate. On the rectangle tangent settled arc, angular speed RMS was 4.447316°/s on the primary interval and 4.447354°/s with the wider interval. No smoothing replaces the primary series.

The machine summaries contain sample-weighted means, signed means, RMS, dispersion, median, absolute p95 and p99, maxima, counts and window durations. Heading and course distributions use circular means and wrapped dispersion around those means. Heading tracking and velocity alignment use wrapped error about zero. Settled straight/curve groups exclude the ±2 s neighborhood of ordinary line-to-arc or arc-to-line joins. Composite acceptance retains every moving tracking tick. Straight and isolated orbit acceptance use the original multirotor time window. Fixed-wing descriptive straight exclusions are two seconds after airborne entry and one second before terminal, leaving 5.400–17.992 s for the speed sweep. Mixed descriptive and acceptance groups retain stop approach, settling, valid completed hover, stationary alignment and resumed acceleration separately.

## Northbound straight

| Behavior | Ground m/s | Mean roll / Euler pitch (°) | Mean body-forward / left m/s | Model alpha (°) | Stall ratio |
|---|---:|---:|---:|---:|---:|
| MC fixed facing east | 5.000 | −19.508 / +0.001 | 0.000 / 5.000 | — | — |
| MC tangent facing north | 5.000 | +0.001 / +19.508 | 5.000 / −0.000 | — | — |
| FW 10 air-total | 10.000 | 0 / −8.000 | 10 / 0 | 8.000 | 1.250 |
| FW 15 air-total | 15.000 | 0 / −3.000 | 15 / 0 | 3.000 | 1.875 |
| FW 20 air-total | 20.000 | 0 / −1.250 | 20 / 0 | 1.250 | 2.500 |
| FW 25 air-total | 25.000 | 0 / −0.440 | 25 / 0 | 0.440 | 3.125 |

Euler pitch is the common rotation about body +Y, positive nose-down in FLU. The fixed-wing model's positive nose-up pitch is the opposite sign. The four fixed-wing straight cases were already airborne at commanded speed with negligible settled acceleration and level path angle. The physical multirotor retained substantial tilt even when straight and nearly unaccelerated. The fixed-heading case translated sideways and the tangent case forward. The measured vertical allocations remained within A4e acceptance, with 0.416 m fixed and 0.403 m tangent tracking altitude RMS. Northbound acceleration/braking horizontal RMS was 0.804/0.847 m/s² fixed and 0.807/0.845 m/s² tangent.

## Common circuits

| Route and behavior | Ground speed mean (m/s) | Actual horizontal travel (m) | Active tracking / observed duration (s) | XTE / altitude RMS (m) |
|---|---:|---:|---:|---:|
| Rectangle MC fixed | 4.993 | 1666.969 | 302.936 / 398.104 | 0.058 / 0.453 |
| Rectangle MC tangent | 4.993 | 1667.223 | 302.984 / 398.152 | 0.023 / 0.453 |
| Rectangle FW 15 air-total | 15.000 | 1538.760 | 102.576 / 102.584 | 0.634 / 0.000 |
| Racetrack MC fixed | 4.992 | 1598.593 | 290.448 / 383.880 | 0.048 / 0.434 |
| Racetrack MC tangent | 4.992 | 1598.848 | 290.496 / 383.936 | 0.022 / 0.434 |
| Racetrack FW 15 air-total | 15.000 | 1474.800 | 98.312 / 98.320 | 0.472 / 0.000 |

Travel includes real acquisition, transit and braking when present. Fixed wing is faster and has no multirotor acquisition or terminal braking requirement. Its larger XTE at these different speeds and its perfectly level model segments do not establish a guidance or realism ranking. Racetrack lap-to-lap XTE RMS was 0.049/0.048 m fixed, 0.022/0.022 m tangent and 0.436/0.506 m fixed wing. The first multirotor tracking lap begins after the initial acceleration phase, so the lap windows are not equal in duration.

The rectangle comparison below reports **RMS / absolute p95** for aircraft attitude and rotational/acceleration quantities. The full three-behavior racetrack and all joins have the same metrics in the machine-readable output.

| Settled straight | Roll (°) | Pitch (°) | Heading rate (°/s) | Body rate magnitude (°/s) | Horizontal accel (m/s²) |
|---|---:|---:|---:|---:|---:|
| MC fixed | 12.58 / 19.51 | 14.91 / 19.51 | 0.04 / 0.07 | 0.12 / 0.21 | 0.009 / 0.028 |
| MC tangent | 0.05 / 0.12 | 19.51 / 19.51 | 0.08 / 0.22 | 0.14 / 0.31 | 0.010 / 0.031 |
| FW | 1.55 / 2.47 | 3.01 / 3.02 | 1.03 / 1.62 | 1.80 / 3.01 | 0.265 / 0.422 |

| Settled curves | Roll (°) | Pitch (°) | Heading rate (°/s) | Body rate magnitude (°/s) | Horizontal accel (m/s²) |
|---|---:|---:|---:|---:|---:|
| MC fixed | 13.69 / 19.27 | 14.13 / 19.45 | 0.05 / 0.06 | 1.51 / 1.64 | 0.385 / 0.391 |
| MC tangent | 2.55 / 2.59 | 19.46 / 19.47 | 4.45 / 4.61 | 4.45 / 4.55 | 0.385 / 0.393 |
| FW | 21.05 / 22.38 | 3.04 / 3.10 | 14.41 / 15.42 | 14.57 / 15.42 | 3.771 / 4.031 |

| Ordinary joins | Line→arc body rate (°/s) | Arc→line body rate (°/s) | Line→arc horizontal accel (m/s²) | Arc→line horizontal accel (m/s²) |
|---|---:|---:|---:|---:|
| MC fixed | 1.89 / 3.50 | 1.37 / 2.05 | 0.286 / 0.471 | 0.274 / 0.388 |
| MC tangent | 3.19 / 4.69 | 3.42 / 4.43 | 0.286 / 0.470 | 0.274 / 0.387 |
| FW | 9.32 / 13.74 | 9.84 / 13.70 | 1.941 / 3.426 | 2.175 / 3.522 |

| Whole active moving tracking | Roll (°) | Pitch (°) | Heading rate (°/s) | Body rate magnitude (°/s) | Horizontal accel (m/s²) |
|---|---:|---:|---:|---:|---:|
| MC fixed | 13.13 / 19.51 | 14.54 / 19.51 | 0.16 / 0.32 | 1.27 / 1.92 | 0.285 / 0.394 |
| MC tangent | 1.88 / 2.60 | 19.47 / 19.51 | 3.24 / 4.59 | 3.30 / 4.56 | 0.285 / 0.395 |
| FW | 13.64 / 21.96 | 3.03 / 3.10 | 9.27 / 15.10 | 10.24 / 15.16 | 2.425 / 3.948 |

## Turns and inclined flight

Analytical level references are ground-speed squared over radius and ground speed over radius. The zero-wind fixed-wing steady bank comparison uses the model's signed convention, `−atan(V_air² κ/g)`. The native guidance also uses `cos(gamma)` for the wind-axis bank term when flight-path angle is nonzero. None of the inclined fixture's segments are turns, so this slice provides no observed inclined-turn bank comparison.

| Turn | Actual center radius (m) | Course rate actual / nominal (°/s) | Lateral accel magnitude actual / nominal (m/s²) | Fixed-wing wind-axis bank actual / nominal (°) |
|---|---:|---:|---:|---:|
| R30 MC tangent left | 30.005 | +9.591 / +9.549 | 0.837 / 0.833 | — |
| R30 MC tangent right | 29.952 | −9.608 / −9.549 | 0.839 / 0.833 | — |
| R30 MC fixed left/right | 29.980 / 30.010 | +9.601 / −9.588 | 0.839 / 0.836 | — |
| Common R65 MC tangent | 65.015 | +4.427 / +4.407 | 0.386 / 0.385 | — |
| Common R65 MC fixed | 64.985 | +4.431 / +4.409 | 0.387 / 0.385 | — |
| Common R65 FW 15 | 65.000 | +13.222 / +13.222 | 3.462 / 3.462 | −19.442 / −19.436 |
| Common R65 FW 20 | 65.000 | +17.630 / +17.630 | 6.154 / 6.154 | −32.109 / −32.100 |
| Wider R160 FW 25 | 160.114 | +9.024 / +8.952 | 3.937 / 3.906 | −21.866 / −21.712 |

At R30 the two tangent cases had roughly 20.03° combined tilt, 9.6°/s body rotation and opposite course-rate signs. Fixed heading held mean heading rate near zero, with about 3.35°/s mean body rotation as the tilt direction revolved. The approximately 0.84 m/s² centripetal demand accounts for only part of the combined tilt. The straight-flight resistance also demands longitudinal tilt. At R65 the 20 m/s fixed-wing case remains within its native tested bank and stall margins. The 25 m/s turn uses the wider authored R160 circuit. A 15 m/s fixed-wing R30 trial is outside this common campaign's feasible choices.

The inclined A6c case completed both climb and descent with 0.332 m altitude RMS. Model air-total and model ground-total stayed 15 m/s in zero wind. Horizontal speed decreased as vertical speed increased, reaching 14.957 m/s at the −1.135 m/s descent sample. Mean flight-path angle was about +3.68° on climb and −3.62° on descent. Derived angular speed RMS rose to 1.01°/s and 0.78°/s respectively, dominated by pitch dynamics. Native multirotor V1 remains constant-altitude for this mission subset.

## Stationary and relative aircraft motion

In the corrected tangent mixed flight, the five-second valid hover had **0.0058 m/s horizontal speed RMS**, **0.094 m/s vertical speed RMS** and **0.027°/s body-rate RMS**. The stationary 180° preparation after hover took **9.440 s** and had about **23.88°/s body-rate p95**. Resumed acceleration had **0.795 m/s²** 3D acceleration RMS. The separate tangent out-and-back also completed its 180° preparation in 9.440 s. The multi-action fixture retained two separate valid hold intervals of five and three seconds; interrupted attempts are excluded from the valid-hover statistics. Flight-state hover duration and covered derivative duration differ by the last sample interval at each boundary.

Relative-motion grids start at the first eligible sample in each contiguous window. Nonoverlapping pairs use linear position interpolation and shortest-arc quaternion SLERP at 15, 30 and 60 Hz. Pairs stay within eligible continuous windows, with no interpolation across a gap or fault. The reported angle is the norm of the relative rotation logarithm; the frame origin is the aircraft, with no payload lever arm or stabilization model.

| Window | 15 Hz translation / rotation p95 (m / °) | 30 Hz | 60 Hz |
|---|---:|---:|---:|
| Rectangle curve, MC fixed | 0.3360 / 0.1090 | 0.1680 / 0.0545 | 0.0840 / 0.0272 |
| Rectangle curve, MC tangent | 0.3353 / 0.3034 | 0.1677 / 0.1517 | 0.0838 / 0.0759 |
| Rectangle curve, FW 15 air-total | 1.0000 / 1.0280 | 0.5000 / 0.5141 | 0.2500 / 0.2570 |
| Mixed valid hover | 0.00973 / 0.00432 | 0.00487 / 0.00214 | 0.00243 / 0.00108 |

Most relative translation in the sampled valid hover was vertical. At 30 Hz its vertical displacement p95 was 0.00487 m and horizontal displacement p95 was 0.00038 m. These distributions measure aircraft-origin displacement rather than pixel motion, blur, image overlap, or payload excitation.

## Reproducibility and figures

Historical corrected mixed repeat traces matched byte-for-byte, including normalized state, lifecycle, events and final motion summary. The A6a fixed-wing rectangle's direct and unified-launcher traces matched byte-for-byte. Reanalyzing the same common exports with the same settings yields deterministic JSON. Five analytical test cases cover constant velocity, uneven-time acceleration, circle curvature, quaternion sign and seam, combined-axis and small rotations, interpolation, invalid data and gaps, lifecycle separation and repeatability. The **216 A6c tests plus 5 motion tests passed**.

[Rectangle ENU and timeline](plots/rectangle.svg) · [Racetrack ENU and timeline](plots/racetrack.svg) · [Heading arrows](plots/heading-arrows.svg) · [Straight attitude](plots/straight-attitude.svg) · [Ordinary joins and turn motion](plots/moving-joins.svg) · [Fixed-wing turning comparisons](plots/fw-turns.svg) · [Relative observation intervals](plots/observation-motion.svg) · [Mixed transients](plots/mixed-transients.svg)

Run from the repository root with Webots on `PATH` and the ROS Jazzy/workspace overlays installed. The script contains the exact mission, profile and environment commands for all 17 fresh cases. The historical roots default to the original A6a, A6b.2 and A6c runtime directories. Override them with `A7_A6A_DIR`, `A7_A6B2_DIR` and `A7_A6C_DIR` when replaying an archive.

```bash
export A7_RUN_DIR=/tmp/vslam-mission-a7-reproduction
bash docs/vslam-mission-a7/reproduce.sh flights
bash docs/vslam-mission-a7/reproduce.sh analysis
```

For analysis of one existing normalized run, use fresh output paths.

```bash
python3 tools/analysis/characterize_mission_motion.py --kind composite \
  --summary /path/to/common.json --states /path/to/states.jsonl \
  --intervals /path/to/intervals.jsonl --output /tmp/motion.json --series /tmp/motion-series.json
```

The underlying normalized states were exported with the A6c offline reader. Raw logs, manifests and intermediate state files are intentionally kept out of the repository. The deliverables are this directory's report, acceptance plan, reproduction script, 10 m/s profile, experiment ledger, motion summary and eight diagnostic SVGs. Added `characterize_mission_motion.py`, `verify_mission_motion.py` and `publish_mission_motion.py` under `tools/analysis`, and `test_mission_motion.py` under the Webots package tests. The common result adapter gained additive read-only motion diagnostics, documented in the existing A6c contract. The unified aerial mission ADR records formal closure.

## Decision and limits

**Outcome A. Formally close MISSION-A0–A7 core unified mission development and proceed to FW-A3.** The evidence is scoped to calm audited worlds, tested speeds and path curvatures, existing aircraft model fidelity, and the current simulator timebase. The fixed-wing rate smoothness reflects a kinematic model. The multirotor reflects physics, motor commands and simulator-derived measurements. Neither establishes sensor-level fidelity or robustness under disturbance. Optional future comparisons can add calibrated gyro-frame verification and payload pose when the corresponding interfaces exist. No wind, disturbances, payload, camera or estimator work was implemented in A7.
