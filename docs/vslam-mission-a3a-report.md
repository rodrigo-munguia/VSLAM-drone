# VSLAM-MISSION-A3a — Standalone fixed-wing path following

**Status:** PASS · **GO for MISSION-A3b**  
**Basis:** [MISSION-A2 geometry](vslam-mission-a2-report.md) · [Mission ADR](adr/unified-aerial-mission-architecture.md) · [FW-A1 model](vslam-fw-a1-report.md)

## Executive summary

The standalone follower consumed the existing compiled paths and completed all 13 deterministic calm-air fixtures using the unmodified FW-A1 integrator at 8 ms. The 15 m/s racetrack and rounded rectangle achieved **0.472 m** and **0.634 m** cross-track RMS. The 20 m/s rectangle passed the same circuit limits with **2.032 m RMS** and **3.899 m maximum**. A separate 160 m-radius racetrack at 25 m/s completed two laps with **0.413 m RMS**. Each completed run retained its last valid airborne state and emitted one completion event.

## Guidance law and design choices

| Alternative | Assessment |
|---|---|
| Curvature feedforward plus cross-track and course feedback | Exact steady curvature feedforward is useful inside an arc. At a line-to-arc join it needs explicit anticipation or smoothing to accommodate the aircraft's bank lag. Separate feedback gains add configuration. |
| Path-distance lookahead with pure pursuit | Selected. It uses the existing bounded projection and path lookahead, yields the nominal curvature on a circle when tracking it, and previews curvature changes without modifying the reference. |
| L1-style lateral acceleration | Shares the lookahead and velocity-relative lateral acceleration geometry. A full L1 implementation would use its own reference-point selection and tuning conventions. The selected follower uses an explicit arc-length lookahead and these fixtures provide no need for another controller. [MIT flight-control lecture on the Park–Deyst–How rule](https://ocw.mit.edu/courses/16-333-aircraft-stability-and-control-fall-2004/03fb92311b62c652e222e14efb49573b_lecture_12.pdf#page=18) |

Let `V` be total airspeed, `vh` horizontal ground speed, `gamma` measured flight-path angle, and `eta` the wrapped bearing from the ground course to the aim point. Path curvature is left positive. The aircraft's positive wind-axis bank lowers the right wing. The nominal reference course rate is `vh * curvature`, and level calm-air bank is `-atan(V² * curvature / g)`.

The implemented preview length is `L = vh * 2.8 s`. Advance this distance from the bounded projection with `Path.lookahead`. At an open endpoint, extend the feedback aim along the terminal tangent when the preview is clipped. The projection, segment gate and termination remain on the authored path. Closed paths use periodic geometry for preview, including on the final lap. The lookahead pursuit curvature is `2 * sin(clamp(eta, ±π/2)) / max(chord, L/2)`. Turning demand translates to `-atan(V² * cos(gamma) * pursuit_curvature / g)` under the FW-A1 steady shallow-climb balance. The projected nominal bank is also reported for comparison. Ground course comes from the snapshot's velocity convention. Aircraft heading and airspeed remain separate observations.

Reference altitude is evaluated at projected progress. The climb command is `atan(preview_grade + altitude_error / (vh * 3 s))`. Preview grade averages the upcoming altitude change, with the terminal grade used over any clipped remainder. The command keeps both terms bounded through the aircraft's flight-path angle limit. The follower clamps the bank demand to the aircraft bank/stall envelope, then slews bank and climb demands at no more than **35°/s** and **12°/s**, further bounded by the aircraft's corresponding rate limits. FW-A1 applies its second-order bank response, pitch-rate limit, load and stall constraints. Desired airspeed remains the profile's constant target. The profile maximum is checked at initialization and against measured airspeed during execution.

The bank response is the existing FW-A1 2 rad/s, damping ratio 0.9 system. A dev preview of 2.2 s completed the 20 m/s rectangle with **3.265 m RMS** and **7.220 m maximum**, missing the declared RMS threshold. Increasing anticipation to 2.8 s gave the bank time to respond before the join and met the same thresholds. Aircraft dynamics, geometry, and test limits were preserved.

## Public interface and progress

| Surface | Contract |
|---|---|
| `prepare(compiled_mission, profile, aircraft_config, settings) -> GuidancePlan` | Analytically preflights one moving block. Returns the validated immutable inputs or raises `GuidanceError` with a source path and item ID where applicable. |
| `initialize(plan, initial_state) -> GuidanceUpdate` | Checks airborne state with the model's observer, verifies the first tangent entry and emits the first command without advancing the aircraft. |
| `update(plan, snapshot, previous_progress) -> GuidanceUpdate` | Consumes exactly one new FW-A1 snapshot. Returns a next `Command`, immutable progress, tracking diagnostics and events. Returns no next command on completion or failure. |
| `Progress` and `Tracking` | Progress stores active section, lap and segment, completed laps, projected and committed distance, previous sim time/position and last command. Tracking links the projection and reference position/tangent/curvature/source IDs to the model snapshot, errors, nominal bank and command limitations. |
| Terminal handling | A terminal progress record is idempotent. The first result carries completion/failure event and any diagnostic. The caller retains the last valid airborne state and ends numerical stepping. |

Entry permits up to **15 m** horizontal distance from the first tangent point, **±5 m** along that tangent, **40°** course error and **5 m** height error. The one-shot acquisition event uses **1 m** and **5°** thresholds. It marks capture while the same controller continues tracking. Combined large offsets can leave the **22 m** tracking corridor before correction. That failure is detected in flight.

After entry, the projection is limited to the active primitive and its current unwrapped occurrence. It can search up to 2 m behind committed progress and at most twice one tick's airspeed distance forward. The committed distance never moves backward. At a segment end, advancement requires actual passage through the tangent plane in the forward direction, from the negative side to the positive side, near-end projected progress, and bounded position/altitude error. A seam advances the lap counter only after the final segment passes that gate. The next projection then uses the new occurrence. A repeated route's initial position can coincide with its terminal position without triggering completion.

## Preflight and rejection behavior

A3a supports the simulator navigation source, fixed-wing continuous guidance with aircraft-managed heading, first-tangent entry, air-total speed and explicit end-simulation terminal/cancel policies. The caller supplies these through the V1 profile. One moving block can contain lines, arcs, repeated orbits, circuits and rounded circuits. Explicit stationary actions and fly-through waypoint gate events are deferred and rejected by source ID. The geometry and model stay in the same registered ENU frame and altitude datum supplied by the caller.

The model's 10–25 m/s cruise range and the profile maximum bound target airspeed. Preflight computes steady bank for each primitive's curvature and grade. It requires **2°** bank reserve below the lesser of the aircraft bank limit and level stall-bank limit, and **2°** reserve below the modeled climb/descent limit. It also rejects primitives too short to resolve a directed crossing at the model tick. These are analytical checks. They do not certify capture, transition tracking, or terrain clearance.

| Rejection example | Diagnostic |
|---|---|
| 25 m/s on the 65 m-radius rectangle | `turn_infeasible`, item `loop`. The nominal level bank is about **44.4°** before reserve. |
| 30 m climb per 100 m horizontal line | `grade_infeasible`, grade angle about **16.7°**. |
| Hover, stopped waypoint or explicit waypoint gate | `unsupported_boundary` with original item and path. |
| Stationary terminal, non-fixed-wing policies or unsupported heading | `unsupported_profile` with profile field path. |
| Nonfinite initial state, excessive entry offset or initial speed above maximum | `invalid_initial_state`, `entry_outside_capture` or `initial_speed_exceeds_maximum`. |
| Repeated timestamp or nonfinite feedback; corrupt segment/lap cursor | `invalid_progress_input` or `invalid_progress`. |
| Deliberate combined entry error of 14 m and 38° away from the path | `tracking_lost` at **0.872 s**, **22.003 m** from reference and still at **15 m/s**. |

## Numerical evidence

Thresholds were fixed before final fixture runs. Straight settled cross-track RMS ≤ **0.5 m**, orbit settled radial RMS ≤ **1 m**, circuit RMS ≤ **3 m** and maximum ≤ **8 m**. Constant-altitude RMS and the climb/descent fixture altitude RMS were checked against **0.5 m**. Settled statistics begin at the later of **8 s** or **2 s after acquisition**. The acquisition limit for the offset cases was **20 s**. All runs require correct directed progression and bounded model motion.

| Fixture | Completion (s) | Cross-track RMS / p95 / max (m) | Additional result |
|---|---:|---:|---|
| Straight at 15 m/s | 21.336 | 0 / 0 / 0 | Constant altitude and course. |
| Straight, ±10 m and ±25° away from track | 21.776 each | 8.264 / 20.319 / 21.128 including acquisition | Capture at **9.584 s** both sides. Settled cross-track **0.340 / 0.793 / 0.808 m**, settled course **0.719 / 1.490 / 1.521°**. |
| Left/right 60 m orbit, nominal entry | 50.272 each | Settled radial RMS **2.58 × 10⁻⁶ m**, max **7.75 × 10⁻⁵ m** | Bank settled at **−20.927° / +20.927°**, matching trim. Lap gates at **25.136 / 50.272 s**. |
| 60 m orbit, 8 m outward and 15° away at entry | 51.120 | 3.288 / 10.645 / 12.944 including acquisition | Capture at **6.744 s**. Settled radial **0.130 / 0.393 / 0.750 m**. Mean bank **−20.998°**. |
| Canonical racetrack at 15 m/s | 98.320 | 0.472 / 1.040 / 1.149 | Lap gates **49.160 / 98.320 s**. |
| Canonical rectangle at 10 m/s | 153.728 | 0.213 / 0.410 / 0.452 | Lap gates **76.864 / 153.728 s**. Minimum stall ratio **1.240**. |
| Canonical rectangle at 15 m/s | 102.584 | 0.634 / 1.135 / 1.454 | Lap gates **51.296 / 102.584 s**. |
| Canonical rectangle at 20 m/s | 77.120 | 2.032 / 3.379 / 3.899 | Lap gates **38.544 / 77.120 s**. Peak command/actual bank **35.000° / 34.924°**. |
| 160 m-radius racetrack at 25 m/s | 134.848 | 0.413 / 0.978 / 1.146 | Two 340 m straights and two semicircles. Lap gates **67.424 / 134.848 s**. |
| 520 m line with +7.5% and −7.5% legs | 34.712 | 0 / 0 / 0 | Altitude **0.332 / 0.738 / 1.487 m**. Peak flight-path angle **4.341°**, peak pitch rate **2.213°/s**, load **0.942–1.028 g**, minimum stall ratio **1.849**. |
| Self-intersecting rounded path at 15 m/s | 87.240 | 0.329 / 0.783 / 1.040 | The cursor visited each crossing branch in order, with no shortcut or unintended lap. |

Acquisition is counted separately from tracking. Turn-transition statistics cover instances within 2.8 s of a reference curvature change. For the canonical racetrack, straight / turn / transition RMS were **0.349 / 0.416 / 0.579 m**, with transition max **1.149 m** and peak realized bank rate **7.335°/s**. For the 15 m/s rectangle those RMS values were **0.426 / 0.651 / 0.652 m**, with transition max **1.454 m** and peak bank rate **8.127°/s**. The 20 m/s rectangle exercised guidance bank saturation with **14.555°/s** peak actual bank rate. Across accepted fixtures, constant-altitude error was zero at logged precision, commanded speeds were held, and the tests checked positive displacement at every tick. There were no FW-A1 envelope violations. The minimum measured stall ratio was **1.240**, above the 1.20 guard.

Two independent replays of the offset straight and nominal left orbit produced identical command, pose, progress and event records, including the lap timestamps. The compiler and guidance inputs remained unchanged.

## Diagnostic plots and reproduction

These are standalone numerical traces.

- [Reference and actual canonical racetrack](vslam-mission-a3a/racetrack.svg)
- [Reference and actual rectangle at 20 m/s](vslam-mission-a3a/rectangle-20.svg)
- [Straight-path acquisition](vslam-mission-a3a/straight-left.svg)
- [Cross-track error and commanded/realized bank](vslam-mission-a3a/turn-response.svg)
- [Climb and descent altitude tracking](vslam-mission-a3a/altitude.svg)

```bash
PYTHONPATH=src/webot_package python3 tools/analysis/validate_mission_a3a.py \
  --plots docs/vslam-mission-a3a --traces /tmp/mission-a3a-traces
```

The optional JSON Lines files store every tick's command, previous-loop model snapshot, time, actual/reference pose, projected/committed progress, segment/source IDs, lap, tangent/curvature, course and altitude errors, envelope limits and events. Summary p95 uses nearest rank over absolute samples.

**69 tests passed** from package source, comprising 13 guidance, 19 MISSION-A1 contract, 25 MISSION-A2 geometry and 12 FW-A1 aircraft tests. The guidance suite verifies import with site packages disabled.

## A3b integration and limitations

In a later opt-in mission mode, the FW-A2a native adapter can load the selected mission and profile independently of aircraft and environment, validate capabilities, compile and preflight before spawning, and replace its finite fixture command generator with `initialize` and `update`. Each supervisor tick should still advance FW-A1 once, apply the integrated pose, and record Webots boundary parity. A finite goal stops simulation after the last valid committed airborne pose. A model or guidance failure should retain that last pose and report its cause. Keep the existing fixture launcher and entry point available. The model and geometry files required no changes. [FW-A2a boundary contract](vslam-fw-a2a/REPORT.md)

The candidate path and measured capture ranges are specific to the tested configuration. The entry gate is a screening bound, with no guarantee that every combination inside it captures. Bank anticipation gives finite tracking error at curvature steps. The guidance exposes airspeed, ground velocity, ground course and aircraft heading separately so future wind-aware guidance can change their relationship. Webots flight, terrain clearance, environmental disturbances, and real-aircraft fidelity were outside A3a.

**GO for MISSION-A3b** for opt-in Webots integration of the validated calm-air subset. Recheck simulator pose parity, progression and termination at the Webots boundary.

## Files created

- `src/webot_package/webot_package/fixed_wing_guidance.py`
- `src/webot_package/test/test_fixed_wing_guidance.py`
- `tools/analysis/validate_mission_a3a.py`
- `docs/vslam-mission-a3a-report.md`
- `docs/vslam-mission-a3a/racetrack.svg`
- `docs/vslam-mission-a3a/rectangle-20.svg`
- `docs/vslam-mission-a3a/straight-left.svg`
- `docs/vslam-mission-a3a/turn-response.svg`
- `docs/vslam-mission-a3a/altitude.svg`
