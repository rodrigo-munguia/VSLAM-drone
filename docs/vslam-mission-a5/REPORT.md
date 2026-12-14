# VSLAM-MISSION-A5 — Tangent heading and forward-oriented flight

**Outcome A. GO for MISSION-A6.** The native multirotor velocity executor tracked the full A4e route set at 5 m/s using the V1 `path_tangent` policy with geometric yaw-rate feedforward. Both R30 directions completed two revolutions, and both canonical circuits completed two laps. The right orbit's horizontal heading-relative velocity-angle RMS dropped from **102.92° with fixed heading to 2.80°**, while lateral velocity RMS dropped from **3.50 to 0.245 m/s**. Position, speed, altitude, heading, forward alignment and reserve all met the declared thresholds. The existing holonomic translation controller is sufficient for this forward-oriented experiment. A separate restrictive controller is unnecessary for the tested routes.

This result uses the A4e settings of E3 authority, 7.0 m/s internal velocity ceiling, 1.30 m/s² reference slew and a 5 m/s mission target. Fixed heading remains the default for existing profiles. No controller gains, physical limits, translation guidance parameters, production defaults or unified behavior were changed.

## Yaw-control audit and implementation

The simulator reports ENU roll, pitch and yaw from the native InertialUnit. Zero yaw faces east; positive yaw rotates toward north. A4a's yaw-only conversion maps ENU velocity to horizontal forward and left axes using measured yaw. The driver's yaw channel receives `angular.z`, subtracts the native gyro body-z reading and applies the existing gain of 2.0 before the alternating motor mixer terms. Positive commands produced positive world heading rotation in the physical smoke tests. The driver applies no additional explicit yaw-rate slew or filter on this path. Guidance retains the existing 1.2/s wrapped heading feedback and ±0.6 rad/s command cap. Gyro body-z is a component in a tilted rotating frame; it differs from the ENU yaw derivative.

The heading policy consumes the common geometry tangent at **bounded, committed path progress**. Translation retains its independent 0.45 s tangent preview, trim and lateral correction. Desired heading is `atan2(tangent_north, tangent_east)`. H0 uses feedback alone. H1, the selected law, adds `wrap(heading(t)-heading(t−dt))/dt` to feedback and applies the same cap to the sum. Using successive samples of the selected tangent makes the term consistent with actual reference progression, including holds and bounded progress. On steady nominal arcs it approximates speed times signed curvature. The nominal rates at 5 m/s for R30, R60 and R65 are 9.55, 4.77 and 4.41°/s. The sequential difference is taken before clipping; no independent yaw-acceleration or lookahead policy was introduced.

The velocity launcher accepts V1 `path_tangent` profiles and an explicit `--tangent-yaw-feedforward` option. The same geometry remains suitable for fixed heading and the fixed-wing executor. Unified native execution rejects tangent profiles and remains fixed heading. No mission schema, common compiler, driver, motor mixer or ROS launch code changed. [Guidance implementation](../../src/webot_package/webot_package/multirotor_guidance.py) · [Launcher](../../src/webot_package/webot_package/multirotor_webots.py)

| Phase | Heading behavior |
|---|---|
| Initialization and altitude acquisition | Command first path tangent through the physical yaw loop. Existing altitude, vertical-speed and heading acquisition gate still applies. |
| Entry acquisition | Retain first tangent; the unmodified position acquisition can translate independently of body heading. |
| Acceleration and active tracking | Follow committed path tangent; compute the wrapped same-reference finite difference when H1 is selected. |
| Braking and hold | Retain the last valid tracking tangent and disable feedforward. Feedback continues to hold that absolute heading. |
| Cancellation and failure | Use the existing brake/hold state machine for cancellation or path failure. A stale source explicitly supplies zero horizontal, vertical and yaw-rate reference; the independent heartbeat guard remains unchanged. |

Continuity uses wrapped differences across ±180° for both feedback and feedforward. The geometry has tangent-continuous joins; the feedforward rate can step at curvature transitions. Actual heading remained continuous across joins and wrap crossings.

## Smoke checks and heading-law comparison

The aligned eastbound route began with near-zero heading offset. The independent 30°-offset line started with zero measured yaw and acquired within 3° of the positive heading command at **4.632 s**, while still in altitude acquisition. The existing northbound route exercised an initial +90° command and the right R30 used a first tangent near ±180°. The right and left orbit traces exercised wrapped angle transitions, with no nearly full-turn correction at the branch cut. All smoke runs physically completed. Zero-speed heading remains path- or hold-defined rather than derived from noisy velocity.

H0 and H1 used the same right R30 one-lap mission and completed in 71.840 s. Only H1 met settled heading and forward-alignment requirements. Both kept excellent geographical tracking and comparable altitude.

| Right R30 comparison | H0 feedback | H1 feedback + feedforward |
|---|---:|---:|
| Cross-track RMS (m) | 0.043 | 0.048 |
| Altitude RMS (m) | 0.150 | 0.150 |
| Heading RMS / absolute p95 (deg) | 10.855 / 10.856 | 2.843 / 2.844 |
| Velocity-angle RMS / absolute p95 (deg) | 10.813 / 10.818 | 2.801 / 2.806 |
| Lateral horizontal velocity RMS (m/s) | 0.938 | 0.244 |
| Mean command / body gyro z / ENU yaw rate (deg/s) | −13.03 / −8.99 / −9.62 | −13.03 / −8.99 / −9.62 |

The similar steady command and realized yaw rates explain the difference. H0 needed roughly 11° of persistent error to generate the command; H1 supplied most of the demand directly from geometric progress. This is a measured heading-reference lag improvement under the same yaw gains and authority.

## Full Webots campaign

The aircraft and scene are the same physical Webots Mavic and audited Earth world used in A4e. SLAM was disabled and native GPS, IMU and gyro supplied navigation. Reference and state share each simulation tick. The fixed-heading rerun used the same two-lap right orbit and matched all **13,687 A4e tick records exactly**. The settled window and guidance/authority thresholds are in the [predeclared acceptance criteria](ACCEPTANCE.md). The composite path, speed and altitude metrics include the full tracking interval and ordinary joins.

| Tangent-heading route | Ground speed mean (m/s) | Cross-track RMS / max (m) | Altitude RMS (m) | Heading RMS (deg) | Velocity-angle RMS (deg) | Lateral RMS (m/s) |
|---|---:|---:|---:|---:|---:|---:|
| North straight | 5.000 | 0.027 / 0.027 | 0.415 | 0.003 | 0.003 | 0.0003 |
| Right R30, two laps | 5.000 | 0.048 / 0.048 | 0.150 | 2.844 | 2.804 | 0.245 |
| Left R30, two laps | 5.000 | 0.005 / 0.012 | 0.176 | 2.831 | 2.792 | 0.244 |
| R65 rectangle, two laps | 4.993 | 0.023 / 0.057 | 0.431 | 1.010 | 1.007 | 0.088 |
| R60 racetrack, two laps | 4.992 | 0.022 / 0.060 | 0.411 | 1.051 | 1.043 | 0.091 |
| Right R30, 4 m/s | 4.000 | 0.033 / 0.033 | 0.169 | 2.482 | 2.449 | 0.171 |

The physical right and left paths covered approximately −719.44° and +719.43° before braking, with mean active radii 29.950 and 30.003 m. Rectangle and racetrack minimum speeds within ±2 s of ordinary joins were **4.998 and 4.997 m/s**. Their transition heading RMS errors were **1.108° and 1.208°**. The active tracking minima including early acceleration-to-tracking handover were approximately 3.95 m/s for the composite routes. There were no stops at moving boundaries.

Every selected tangent route had positive forward horizontal velocity throughout its evaluated moving samples. Near-hover samples are excluded from angular alignment statistics by the 2 m/s filter. For the right orbit, fixed-to-tangent lateral RMS improved from 3.501 to 0.245 m/s and positive forward fraction from 51.1% to 100%. Cross-track RMS changed from 0.060 to 0.048 m, altitude RMS from 0.123 to 0.150 m and total simulation duration from 109.496 to 109.272 s. On the rectangle, lateral RMS improved from 3.361 to 0.088 m/s with altitude RMS essentially unchanged (0.431 m). The northbound straight changed from almost pure leftward motion at fixed yaw to almost pure forward motion in tangent mode. The tangent policy altered startup yaw and hence physical attitude during acquisition; comparison windows and startup/terminal metrics are kept separate.

Acquisition deliberately remained holonomic. Above 2 m/s, the north straight, rectangle and racetrack acquired their entries with backward motion relative to the retained entry heading, with alignment-angle RMS of 172°, 119° and 147° during those intervals. The two nominal orbits had no entry-acquisition samples above 2 m/s. Once accelerating along the path, forward velocity was positive in every above-threshold sample, with angle RMS 0.11° on the straight, 2.70° and 2.65° on the two orbits, and 1.02° and 0.55° on the circuits. The same positive-forward fraction held in normal braking above 2 m/s, with angle RMS 0.12° on the straight, 0.86° and 0.99° on the orbits, and 0.51° and 0.54° on the circuits. Curved cancellation braking measured 3.46° and 0.23 m/s lateral RMS over that speed band.

The right and left turns had mean signed roll **+5.52° and −5.51°**, approximately **19.28° forward pitch**, and combined tilt near **20.03°**. The fixed right orbit instead distributed horizontal attitude demand across roll and pitch, with about 13.99° and 14.38° RMS. GPS-differenced horizontal acceleration projected into the measured heading frame was about −0.84/+0.84 m/s² laterally for opposite turns and approximately −0.03 m/s² longitudinally on each. These are net accelerations. The sustained required thrust inferred from pitch remains distinct from net longitudinal acceleration. The heading-relative velocity angle is a horizontal geometric angle and should not be interpreted as an aerodynamic sideslip measurement.

The right orbit's p95 reserves for reference magnitude, vector slew, correction, acceleration, and target tilt were **0.697 m/s, 0.242 m/s², 1.162 m/s, 1.099 m/s², and 5.754°**. The settled yaw-rate reserve was **21.35°/s**. Left orbit yaw signs inverted, with body gyro-z about +8.97°/s and derived ENU heading rate about +9.60°/s. No settled yaw saturation was observed. The right orbit transient cap was active while physically acquiring the roughly 180° entry heading. Both circuits had zero yaw saturation during the run. A separate right-orbit repeat logs all three native body gyro components; the z measurement matched the driver's yaw-rate input. The reference, feedback/feedforward contributions, controller commands, positions and IMU/gyro values are logged directly or reconstructed as identified in the [runtime summary](runtime-summary.txt).

## Altitude, lifecycle and repeatability

Altitude stayed within the 0.50 m RMS band, including the straight and both composite routes where A4e found sensitivity to startup state. The tangent and fixed rectangles both produced about 0.431 m altitude RMS at the frozen slew parameter. The data did not show progressive yaw-induced altitude loss. The existing vertical correction command and collective are logged alongside combined tilt. No altitude-controller or vertical-deadband adjustment was made.

Cancellation during the right R30 active turn at **50.824 s** returned 130 after holding at **57.880 s**. The aircraft displaced **14.54 m** horizontally while braking. The commanded hold heading stayed constant; feedforward became zero at braking, and final yaw-rate command magnitude was under 0.0001 rad/s. All nominal completions produced one completion event. The stale-source test reported failure at **33.088 s**, after substituting zero velocity and yaw command at **30.080 s**. Existing exclusive native ownership and heartbeat termination remain in place.

The rendered fast and no-rendering realtime right R30 runs matched **all 13,659 tick records**, including trajectory, heading, commands and mission events. The separate accelerated full-gyro repeat also matched after removing the extra observation field. This establishes repeatability for this simulator and fixture.

## Reproduce

From the repository root in the installed Webots and ROS Jazzy environment:

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export PYTHONPATH="src/webot_package:$PYTHONPATH" PYTHONDONTWRITEBYTECODE=1
o=/tmp/mission-a5
a=docs/vslam-mission-a4a
c=docs/vslam-mission-a4c
d=docs/vslam-mission-a5
e=docs/vslam-mission-a4e
shared=docs/contracts/examples
mkdir -p "$o"
settings=(--authority --experimental-speed --experimental-headroom --max-tilt-deg 25 \
  --max-horizontal-accel 4.5 --max-reference-slew-mps2 1.30)
fly() {
  local label=$1 mission=$2 profile=$3
  shift 3
  python3 -m webot_package.multirotor_webots "${settings[@]}" --mission "$mission" \
    --profile "$profile" --log "$o/$label.jsonl" "$@"
}
p="$d/tangent-5.profile.json"
ff=(--tangent-yaw-feedforward)
fly aligned "$a/east.mission.json" "$p"
fly offset "$d/heading-offset.mission.json" "$p"
fly H0 "$a/right30.mission.json" "$p"
fly H1 "$a/right30.mission.json" "$p" "${ff[@]}"
fly straight "$c/north-authority.mission.json" "$p" "${ff[@]}" \
  --render --images "$o/straight-images" --capture-at 55
fly right "$e/right30-two-laps.mission.json" "$p" "${ff[@]}" \
  --render --images "$o/right-images" --capture-at 55
fly left "$e/left30-two-laps.mission.json" "$p" "${ff[@]}" \
  --render --images "$o/left-images" --capture-at 55
fly rectangle "$shared/earth-rectangle.mission.json" "$p" "${ff[@]}" \
  --render --images "$o/rectangle-images" --capture-at 120
fly racetrack "$shared/earth-racetrack.mission.json" "$p" "${ff[@]}"
fly lower "$a/right30.mission.json" "$d/tangent-4.profile.json" "${ff[@]}"
fly fixed "$e/right30-two-laps.mission.json" docs/vslam-mission-a4d/h3.profile.json
fly stale "$a/right30.mission.json" "$p" "${ff[@]}" --inject-fault stale
fly right-realtime "$e/right30-two-laps.mission.json" "$p" "${ff[@]}" --mode realtime
fly right-gyro "$e/right30-two-laps.mission.json" "$p" "${ff[@]}"
fly cancelled "$e/right30-two-laps.mission.json" "$p" "${ff[@]}" --mode realtime
# Interrupt the final orbit once cruise is established.
python3 tools/analysis/validate_mission_a5.py "$o" --plots "$o/plots"
# Add --fixed-logs /tmp/mission-a4e to include the earlier matched-route baseline comparisons.
```

## Evidence and regressions

- [Same R30 orbit with fixed and tangent heading arrows](plots/fixed-versus-tangent.svg)
- [Straight heading and motion](plots/straight-heading.svg) · [Right orbit](plots/right-heading.svg) · [Left orbit](plots/left-heading.svg)
- [Rectangle heading and line/arc transitions](plots/rectangle-heading.svg) · [Racetrack](plots/racetrack-heading.svg) · [Cancellation](plots/cancelled-heading.svg)
- [Numerical distributions, reserves, timing, A4e comparisons and repeatability](runtime-summary.txt)

| Northbound straight | Right R30 |
|---|---|
| ![Webots straight capture](screenshots/straight.jpg) | ![Webots right orbit capture](screenshots/right.jpg) |
| **Left R30** | **Rounded rectangle** |
| ![Webots left orbit capture](screenshots/left.jpg) | ![Webots rectangle capture](screenshots/rectangle.jpg) |

All **186 selected tests** passed, including A4e's 180 regressions and six new heading tests. The shared fixed-heading runtime passed with exact parity. No unrelated ROS waypoint regression was rerun because shared driver, controller and ROS behavior were unchanged.

Changed [native guidance](../../src/webot_package/webot_package/multirotor_guidance.py), [native launcher](../../src/webot_package/webot_package/multirotor_webots.py) and the [unified aerial mission ADR](../adr/unified-aerial-mission-architecture.md). Added [heading tests](../../src/webot_package/test/test_multirotor_heading.py), [analysis script](../../tools/analysis/validate_mission_a5.py), [5 m/s profile](tangent-5.profile.json), [4 m/s profile](tangent-4.profile.json), [offset smoke route](heading-offset.mission.json), and the report, criteria, numerical summary, SVG plots and viewport captures in this directory.

**GO for MISSION-A6 using the validated native tangent-heading configuration.** The evidence covers calm Webots Earth routes at 4–5 m/s and radii of 30 m or more. The yaw-only alignment angle is an experiment metric; the experiment did not estimate physical aerodynamic sideslip. Production defaults, fixed-heading execution, common geometry and unified execution remain as before.
