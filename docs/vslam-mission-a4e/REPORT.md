# VSLAM-MISSION-A4e — Curvature-compatible velocity-reference slew

**Outcome A. GO for MISSION-A5 with the demonstrated experimental configuration.** At **1.30 m/s² horizontal reference slew**, E3 physical authority (25° / 4.5 m/s²), and a 7.0 m/s internal ceiling, the Webots Mavic sustained 5 m/s on the straight, completed two laps of each left and right R30 orbit, and completed two laps of the common R65 rectangle and R60 racetrack. All passed speed, tracking, altitude, heading and reserve thresholds. Cancellation reached hold from 5 m/s. Production defaults remain 0.85 m/s² reference slew and 12° / 2.5 m/s² authority.

The 1.50 m/s² sweep candidate solved the R30 tracking problem, but missed altitude acceptance on the straight and both shared circuits. A focused 1.30 m/s² follow-up retained the required R30 slew reserve and passed the full route set. That lifecycle sensitivity is part of the experimental result, so use the tested setting for the next slice.

## Guidance-slew audit and parameterization

The native velocity implementation in [multirotor guidance](../../src/webot_package/webot_package/multirotor_guidance.py) evaluates a tangent 0.45 seconds of target-speed lookahead along the bounded projected path. It adds integral speed trim (0.6/s, clamped between zero and profile ceiling minus target speed), then adds normal correction (0.8/s, capped at 1.2 m/s) before magnitude-limiting the combined ENU reference. The shared horizontal slew limits the Euclidean difference between that reference and the previous applied ENU vector. Directional rotation, tangential trim and cross-track correction all consume the same vector budget. The native tick adapter then converts the applied reference to body frame using measured yaw. Body velocity P feedback, physical acceleration and combined tilt limits, attitude slew and motor mixing remain in the existing driver.

The dedicated native launcher now accepts `--max-reference-slew-mps2`. It validates a finite positive value up to 2.0 m/s², records the effective setting in metadata, and rejects overrides for the unified executor. The scalar uses the existing algorithm and applies during acquisition, acceleration, active tracking, braking and hold. The acceleration-to-tracking marker and trim-enable time retain the original target/0.85 + 0.5 s timing. The measured-speed guard, 12 m corridor and independent heartbeat are unchanged. The existing driver, ROS modes and unified guidance implementation were outside the change. [Native launcher](../../src/webot_package/webot_package/multirotor_webots.py)

The hypothesis is a vector-rate requirement rather than a thrust requirement. At constant command magnitude 6.415 m/s and ground speed 5 m/s, tangent rotation on R30 needs approximately `6.415 × 5 / 30 = 1.069` m/s². R65 and R60 need approximately 0.493 and 0.535 m/s². The 0.85 m/s² vector budget cannot supply the nominal R30 rotation. The analysis differentiates consecutive post-magnitude vectors and applied vectors, measures their angular separation, and resolves the differences parallel and normal to the prior vector. These are reconstructed from native commands logged at 8 ms. Position, speed and attitude use native sensor values at the same boundary.

## Progressive R30 ablation

The untouched S0 default reproduced the A4d H3 orbit **exactly over all 7,236 tick records**. It stalled in directional response with applied vector rate pinned to 0.85 m/s², directional lag p95 **22.47°**, correction at its cap throughout the analyzed interval, and nearly 12 m radial error before the corridor guard braked. Physical acceleration and target tilt still had reserve. The table uses the predeclared settled interval except S0, which aborted and is summarized over its last available 9.992 s. [Acceptance and windows](ACCEPTANCE.md)

| Run | Slew (m/s²) | Mean speed (m/s) | Radial RMS / max (m) | p95 requested / applied slew (m/s²) | p95 rate reserve | Result |
|---|---:|---:|---:|---:|---:|---|
| S0 | 0.85 | 4.990 | 8.096 / 11.998 | 0.991 / 0.850 | −16.6% | Corridor abort, incomplete |
| S1 | 1.10 | 4.991 | 0.061 / 0.104 | 1.070 / 1.070 | 2.7% | One lap, insufficient reserve |
| S2 | 1.25 | 4.991 | 0.061 / 0.104 | 1.070 / 1.070 | 14.4% | One lap, below 15% criterion |
| S3 | 1.50 | 4.991 | 0.061 / 0.104 | 1.070 / 1.070 | 28.7% | One lap, passed orbit gate |

At S1–S3, settled direction lag and correction-cap activity fell to zero at logged precision. The right-orbit rate remained close to 1.07 m/s² as the cap increased, with the rate predominantly perpendicular to the prior vector. This is consistent with the reference rotation hypothesis. Since the existing 1.2 m/s normal correction had ample reserve once slew was adequate, no lateral cap ablation was justified.

### Why 1.30 m/s² was selected

S3 passed both two-lap R30 orbits and the lateral/speed metrics on both shared circuits. Its northbound straight, R65 rectangle and R60 racetrack altitude RMS were **0.546, 0.545 and 0.545 m** respectively, outside the 0.50 m criterion. A focused 2.0 m/s² straight probe reached 0.444 m altitude RMS. A 1.30 m/s² straight probe reached 0.433 m and offered more than 15% expected R30 rate reserve. We used that lower scalar for the final complete campaign. S4 was used only for the straight diagnostic. There was no full factorial campaign and no E4 physical authority run.

The 1.50 m/s² straight's settled altitude sat near 44.454 m against a 45 m target. The resulting positive climb command is approximately 0.437 m/s from the existing altitude gain. While translating, the legacy altitude hold branch ignores corrections smaller than 0.45 m/s. The measured offset is consistent with a different altitude setpoint retained through the faster startup transient and that existing deadband. The private vertical state was not instrumented, so the retained setpoint is a source-grounded explanation rather than an observed trace. No altitude gains, thresholds or phase-specific slew policy were changed.

## Final operational runs at 1.30 m/s²

All final routes used E3/H3, fixed absolute heading, the A4d measured-speed guard, and the same Webots Earth scene and physical aircraft. The two R30 inputs were copied from the prior one-lap routes with only IDs and lap counts changed. The rectangle and racetrack used the original common JSON files. Straight and orbit metrics are settled; composite metrics cover all tracking ticks including the ordinary joins.

| Mission | Mean speed (m/s) | Cross-track RMS / max (m) | Speed RMS (m/s) | Altitude RMS (m) | Heading RMS (deg) | Laps |
|---|---:|---:|---:|---:|---:|---:|
| North straight | 5.000 | 0.076 / 0.076 | 0.00004 | 0.433 | 0.003 | Open |
| R30 right | 4.997 | 0.060 / 0.104 | 0.015 | 0.123 | 0.845 | 2 |
| R30 left | 5.004 | 0.061 / 0.092 | 0.016 | 0.179 | 0.848 | 2 |
| R65 rectangle | 4.993 | 0.058 / 0.114 | 0.070 | 0.431 | 0.296 | 2 |
| R60 racetrack | 4.993 | 0.048 / 0.099 | 0.072 | 0.411 | 0.299 | 2 |
| R30 right, 4 m/s | 3.996 | 0.056 / 0.089 | 0.010 | 0.191 | 0.398 | 1 |

The right and left orbits travelled −720.50° and +719.42° before braking, with mean actual radii of 30.010 and 29.980 m. Their p95 requested slew was 1.081 and 1.082 m/s², leaving **0.219 and 0.218 m/s²** reserve, or **16.9% and 16.8%**. The smallest respective reserves across those R30 runs were 0.566 m/s internal magnitude, 1.119 m/s lateral correction, 0.742 m/s² physical acceleration, and 3.908° target tilt. In settled tracking, none of those stages clipped. The independent measured speed guard had no events. At 4 m/s the peak realized speed was 4.021 m/s, and the radial and altitude results remained within the prior A4d envelope.

The rectangle reported 15 segment entries and its two laps at 238.232 and 391.064 s. The racetrack reported 7 entries and its two laps at 230.256 and 376.840 s. Minimum speed within two seconds of ordinary joins was 4.990 m/s and 4.994 m/s respectively. Rectangle cross-track RMS remained 0.058 m, matching the A4d result at reported precision.

## Acceleration, braking and failure behavior

The common scalar allowably changes reference magnitude as well as direction. The selected northbound run's 0.16 s-differenced longitudinal acceleration peaked at 1.163 m/s² during startup versus about 0.84 m/s² under the old scalar. The selected 5 m/s missions' maximum speed was 5.035 m/s. Straight braking travelled **14.94 m in 7.088 s** with 44.567–45.113 m altitude and 19.508° peak combined tilt, compared with about 21.4 m and 9.528 s in A4d. Rectangle and racetrack brake travel was about 14.70 m each. Both R30 runs finished below 0.06 m/s horizontal speed. The 5 m/s operator cancellation began at 60.824 s and returned 130 at 67.912 s after 14.94 m travel and stable terminal hold. The existing trim reset and final zero command occurred.

At 1.30 m/s², a stale-source test substituted zero horizontal reference at 39.920 s and reported failure at 42.920 s. An independent native-controller-loss test terminated simulation at 40.576 s with the monitor's heartbeat-expiry cause. Native command ownership did not change. The measured paths and brakes stayed inside the audited Earth footprint. The extended straight stopped around 205 m north in a site extending to ±250 m, with the original spawn and altitude acquisition. This confirms observed stopping room; it is not collision-clearance certification.

A4e keeps the isotropic scalar. A parallel/perpendicular policy could preserve the smaller longitudinal slew while permitting the necessary rotation, but it would require a defined reference direction near zero speed, a combined bound and additional clipping cases. Lifecycle-specific limits would preserve the old launch and brake transients but require phase transitions and their own regression campaign. The selected scalar already meets this slice's criteria. A5 will still need to validate its heading behavior independently.

## Reproduce

Run from the repository root with the installed Webots and sourced Jazzy workspace.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export PYTHONPATH="src/webot_package:$PYTHONPATH" PYTHONDONTWRITEBYTECODE=1
out=/tmp/mission-a4e
a=docs/vslam-mission-a4a
c=docs/vslam-mission-a4c
d=docs/vslam-mission-a4d
e=docs/vslam-mission-a4e
shared=docs/contracts/examples
mkdir -p "$out"
common=(--authority --experimental-speed --experimental-headroom --max-tilt-deg 25 --max-horizontal-accel 4.5)
fly() {
  local label=$1 mission=$2 profile=$3
  shift 3
  python3 -m webot_package.multirotor_webots "${common[@]}" --log "$out/$label.jsonl" \
    --mission "$mission" --profile "$profile" "$@"
}
p="$d/h3.profile.json"
north="$c/north-authority.mission.json"
fly S0 "$a/right30.mission.json" "$p"
fly S1 "$a/right30.mission.json" "$p" --max-reference-slew-mps2 1.10
fly S2 "$a/right30.mission.json" "$p" --max-reference-slew-mps2 1.25
fly S3 "$a/right30.mission.json" "$p" --max-reference-slew-mps2 1.50
fly S4-straight "$north" "$p" --max-reference-slew-mps2 2.00
routes() {
  local prefix=$1 rate=$2
  local slew=(--max-reference-slew-mps2 "$rate")
  fly "${prefix}straight" "$north" "$p" "${slew[@]}"
  fly "${prefix}right" "$e/right30-two-laps.mission.json" "$p" "${slew[@]}" \
    --render --images "$out/${prefix}images" --capture-at 50
  fly "${prefix}left" "$e/left30-two-laps.mission.json" "$p" "${slew[@]}"
  fly "${prefix}rectangle" "$shared/earth-rectangle.mission.json" "$p" "${slew[@]}"
  fly "${prefix}racetrack" "$shared/earth-racetrack.mission.json" "$p" "${slew[@]}"
  fly "${prefix}lower" "$a/right30.mission.json" "$d/h3-lower.profile.json" "${slew[@]}"
}
routes "" 1.50
routes narrow- 1.30
fly narrow-stale "$north" "$p" --max-reference-slew-mps2 1.30 --inject-fault stale
fly narrow-controller "$north" "$p" --max-reference-slew-mps2 1.30 --inject-fault controller
fly narrow-cancelled "$north" "$p" --max-reference-slew-mps2 1.30 --mode realtime
# Interrupt after reaching 5 m/s.
python3 tools/analysis/validate_mission_a4e.py "$out" --plots "$out/plots"
```

S0 and the injected fault cases return 1; live cancellation returns 130.

## Evidence and regressions

- [Slew sweep](plots/slew-ablation.svg) · [S0 vector lag and correction saturation](plots/S0-telemetry.svg) · [S0 widened flight path](plots/S0-trajectory.svg)
- [Final right R30 path](plots/narrow-right-trajectory.svg) · [Final left R30 path](plots/narrow-left-trajectory.svg) · [R30 vectors and reference-rate telemetry](plots/narrow-right-telemetry.svg)
- [Rectangle](plots/narrow-rectangle-trajectory.svg) · [Racetrack](plots/narrow-racetrack-trajectory.svg) · [Racetrack speed and join telemetry](plots/narrow-racetrack-telemetry.svg)
- [Straight acceleration and normal braking](plots/narrow-straight-telemetry.svg) · [Cancellation](plots/narrow-cancelled-telemetry.svg) · [Actual Webots R30 viewport at 50 s](screenshots/right-r30.jpg)
- [Runtime summary including RMS/p95/max, reserve, exact intervals, physical bounds and lifecycle](runtime-summary.txt)

All **180 selected tests** passed, including the 175 A4d regressions and five focused A4e tests. The S0 native baseline matched all 7,236 prior tick objects exactly. Explicitly tested validation includes the scalar range, baseline default, constant-magnitude vector rotation, braking and trim reset, corridor and speed guards, metadata and unified rejection. ROS driver code, waypoint execution, fixed-wing, mission schema, geometry, world assets, Zaca and SLAM were outside the change. No new ROS waypoint runtime was required.

Changed [velocity guidance](../../src/webot_package/webot_package/multirotor_guidance.py) and [native launcher](../../src/webot_package/webot_package/multirotor_webots.py). Added [focused tests](../../src/webot_package/test/test_multirotor_reference_slew.py), [analysis tool](../../tools/analysis/validate_mission_a4e.py), [right two-lap mission](right30-two-laps.mission.json), [left two-lap mission](left30-two-laps.mission.json), criteria, report, numerical summary, 17 plots and the viewport capture.

**GO for MISSION-A5 with E3/H3 and 1.30 m/s² reference slew as an explicitly selected experiment.** The result validates the fixed-heading route set flown here. It does not make a heading-policy change or promote an experimental setting to the default.
