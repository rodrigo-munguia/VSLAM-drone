# VSLAM-MISSION-A4d — Velocity-reference headroom

**Outcome B. Straight flight and the 65 m-radius rectangle passed at 5 m/s. The 30 m-radius orbit remains outside the demonstrated 5 m/s envelope. NO-GO for MISSION-A5 on the full route set.**

Increasing internal reference headroom resolved the A4c straight-flight plateau. At 25° / 4.5 m/s², the aircraft sustained **5.000 m/s** with about **6.415 m/s** of applied reference. A **7.0 m/s internal ceiling** also met the predeclared reserve on the two-lap shared rectangle, with **0.058 m** full-window cross-track RMS. At the same ceiling, the 30 m orbit exceeded the 12 m tracking corridor and entered controlled braking. In that orbit the horizontal velocity-vector slew and cross-track correction were limiting, while acceleration, attitude and vector magnitude retained reserve. E4 was therefore not invoked. Keep H3 available for the demonstrated wider-radius 5 m/s routes and retain the A4c E2 4 m/s fallback.

## Source audit and experimental configuration

The [reference audit](REFERENCE-AUDIT.md) traces the V1 speed fields through `Guidance.tick`, the native tick adapter and the Mavic velocity branch. The desired horizontal ENU reference uses 0.45 seconds of tangent lookahead, the mission speed plus integral trim, and cross-track correction normal to the projected tangent. Trim integrates scalar measured ground-speed error at 0.6/s and clamps to [0, profile maximum minus target]. The scalar clamp bounds stored trim. It does not back-calculate trim from saturation of the combined vector. Normal correction uses 0.8/s gain with a ±1.2 m/s cap. The combined vector is magnitude-limited to the profile maximum and changes by at most 0.85 m/s² in ENU. The driver uses the measured yaw for body-frame conversion and applies the existing velocity feedback at 2.5/s, with no extra native velocity cap below the profile maximum. The separate acceleration-to-attitude limits and the attitude slew then act on the resulting demand.

The V1 field `speed.max_mps` already acts as the native velocity executor's internal vector ceiling. A4d retains that meaning and adds explicit `--experimental-headroom` alongside `--experimental-speed`. This permits a profile ceiling up to 7.0 m/s on `--executor velocity`, with mission target still capped at 5 m/s. The original 4/4.5 m/s default and 5/5.5 m/s A4c opt-in ranges still apply without the new flag. Unified execution rejects the headroom flag. It retains its existing velocity limit. The native driver, gains, motors, physical plant, propulsion and attitude slew were not edited.

The trim algorithm and gain remain as in A4c. In H2, the existing bound automatically increases to 1.5 m/s. In H3 it increases to 2.0 m/s. On controlled braking, cancellation or source failure, trim is cleared. The existing velocity-vector slew then brings the horizontal reference to zero, with the existing zero-reference fail-safe for a missing producer. No new low-level braking logic was introduced.

With headroom enabled, the independent measured horizontal speed guard applies during acceleration and tracking. Speed above `min(5.70, target + 0.70)` m/s for 0.24 consecutive simulation seconds fails the mission into controlled braking. A sample at or below the threshold resets persistence. There were no live guard events; tests injected both transient and sustained overspeed. Metadata records the threshold, persistence, mission target, internal reference limit and A4c authority. The existing synchronous 8 ms command ownership, independent heartbeat monitor and ROS ingress isolation are reused. [Predeclared thresholds and reserve tests](ACCEPTANCE.md)

## Progressive straight-flight sweep

All cases used the same A4c 210 m northbound straight, 45 m reference altitude, fixed absolute yaw and E3 authority (25°, 4.5 m/s²), with SLAM disabled. The columns use the settled window beginning 15 s after tracking entry. The predicted equilibrium ceiling uses the A4c empirical factor of 0.7825. H2 and H3 were regulated by measured speed below those ceilings.

| Trial | Internal ceiling (m/s) | Predicted equilibrium ceiling (m/s) | Realized mean (m/s) | Applied reference (m/s) | Mean trim (m/s) | Settled speed RMS (m/s) |
|---|---:|---:|---:|---:|---:|---:|
| H0 | 5.5 | 4.304 | 4.285 | 5.500 | 0.500 | 0.715 |
| H1 | 6.0 | 4.695 | 4.676 | 6.000 | 1.000 | 0.324 |
| H2 | 6.5 | 5.086 | 5.000 | 6.415 | 1.414 | 0.00004 |
| H3 | 7.0 | 5.478 | 5.000 | 6.415 | 1.414 | 0.00004 |

The H0 rerun matched all 11,782 A4c E3 velocity tick records after excluding the new diagnostic field. H1 remained reference-saturated at cruise. H0 and H1 were approximately 0.019 m/s below the empirical ceiling. H2 tracked 5.000 m/s for 24.824 settled seconds, with 0.076 m cross-track RMS, 0.096 m altitude RMS and 0.0034° yaw RMS. The applied reference was about 0.025 m/s above the original 6.39 m/s hypothesis. The measured acceleration demand p95 was 3.539 m/s² and mean realized combined tilt was 19.508°. H2's p95 reference, acceleration and target tilt reserves were **0.085 m/s**, **0.961 m/s²** and **5.160°**, respectively. Its reference, acceleration, tilt and horizontal-reference slew were inactive as limiters during settled straight tracking. H3 gave more reference reserve with the same realized speed and trim. This shows that profile headroom supports the existing controller's steady-flight offset without changing the target.

## Curved flight and reserve

The original shared mission files and common path compiler were used. Composite metrics include the full tracking interval and ordinary joins. For H3's aborted orbit, the RMS values describe its final 9.992 available tracking seconds; that window is exploratory.

| Fixture | Mean speed (m/s) | Cross-track RMS / max (m) | Speed RMS (m/s) | Altitude RMS (m) | Heading RMS (deg) | Outcome |
|---|---:|---:|---:|---:|---:|---|
| H2 right orbit, R30, 5 m/s | 4.987 | 9.542 / 11.079 | 0.061 | 0.090 | 0.605 | Completed one lap outside radial and reserve targets |
| H3 right orbit, R30, 5 m/s | 4.990 | 8.096 / 11.998 | 0.026 | 0.091 | 0.724 | 12 m corridor abort before completing a lap |
| H2 rectangle, R65, 5 m/s | 4.993 | 0.058 / 0.114 | 0.067 | 0.100 | 0.296 | Two laps; reference reserve below criterion |
| H3 rectangle, R65, 5 m/s | 4.993 | 0.058 / 0.114 | 0.067 | 0.100 | 0.296 | Two laps; tracking and reserve passed |
| H3 right orbit, R30, 4 m/s | 3.996 | 0.057 / 0.089 | 0.011 | 0.205 | 0.397 | One lap; lower target maintained |

The H2 orbit used the combined vector clamp during 58.4% of its settled interval and the scalar trim clamp during 28.9%. Its mean actual radius was 39.425 m. This motivated the H3 confirmation. H3 removed scalar and vector magnitude clipping, but the applied vector still differed from the post-magnitude target throughout the orbit. The normal correction reached 1.2 m/s in all of the post-settling samples. The aircraft widened to approximately 42 m radius at abort. There was no acceleration clamp or target tilt clamp, and realized tilt peaked at 20.054° in cruise. H3 retained 0.157 m/s of p95 vector magnitude headroom in the post-settling samples.

The shared cause indicated by these runs is the 0.85 m/s² ENU **vector** slew. A reference of approximately 6.4 m/s rotating around a 30 m orbit flown at 5 m/s needs approximately `6.4 × 5 / 30 = 1.07` m/s² of reference-vector change before corrections. H3 still limited the vector's turning rate, and the cross-track correction reached its existing cap. At R65, the corresponding estimate is about 0.49 m/s², and the actual rectangles had no active horizontal vector slew after tracking entry. The 4 m/s R30 orbit needed approximately 0.68 m/s² and flew with a mean radius of 30.022 m and maximum speed of 4.021 m/s. The evidence supports investigating the lateral correction and vector-rate policy separately. Raising physical authority would leave the active upstream limits in place.

Both rectangles logged 15 segment entries, 2 laps at 238.592 and 391.424 s, and one completion. Minimum ground speed within ±2 s of the joins was 4.990 m/s. Settled mean was 5.000 m/s. H2's p95 reference reserve on this route was 0.041 m/s. H3 had **0.541 m/s** reference, **0.846 m/s²** acceleration and **4.489°** combined target tilt reserve. Both had zero settled amplitude saturation, but H3 is the lowest tested ceiling that also met the rectangle's quantitative reserve. The R60 racetrack was deferred under the gate requiring the 30 m orbit and rectangle to pass.

## Braking, ownership and clearance

The northbound H2 straight and rectangle started braking at approximately 5.000 and 4.997 m/s. They traveled 21.40 and 21.14 m over 9.528 and 9.496 s, and entered terminal hold at 0.057 and 0.046 m/s. During braking, altitude stayed between 44.904 and 45.451 m on the straight, and 59.897 and 60.456 m on the rectangle. Realized combined tilt remained under 20° during both brakes. The H3 orbit corridor fault also entered controlled hold after 21.49 m of braking travel.

Live cancellation from 5.000 m/s began at 60.912 s and returned 130 after hold at 70.440 s. It traveled 21.40 m with a final speed of 0.057 m/s, zero horizontal command and zero trim. Telemetry confirms zero trim throughout normal braking, corridor-failure braking and cancellation. None of the successful missions emitted more than one completion event. Independent native ownership remains the existing A4c mechanism.

The 500 × 500 m terrain is unchanged. Acquisition used the original center-area spawn and vertical ascent before translating toward the entry. The northbound route extends from −20 to 190 m north; the measured terminal hold at 211.174 m leaves 38.826 m to the north terrain edge before airframe allowance. Cancellation finished at 117.013 m. The measured rectangle, including acquisition and braking, stayed within E [−119.925, 120.076] and N [−100.272, 99.985] m. The failed H3 orbit, including braking, remained within E [−33.426, 11.445] and N [−0.336, 77.284] m. Its tracking/braking altitude stayed at or above 44.16 m. Against the prior audited 22.073 m obstacle-top bound and 4 m allowance, that implies more than 18 m vertical separation after altitude acquisition. The vertical takeoff starts below that global obstacle-top bound and reuses the audited spawn. These are bounds on the observed corridor and staging assumptions. They are not collision-clearance certification.

## Reproduction

Run from the repository root with the installed Webots and ROS Jazzy environment.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export PYTHONPATH="src/webot_package:$PYTHONPATH"
export PYTHONDONTWRITEBYTECODE=1
d=docs/vslam-mission-a4d
c=docs/vslam-mission-a4c
a=docs/vslam-mission-a4a
e=docs/contracts/examples
out=/tmp/mission-a4d
mkdir -p "$out"
flight() {
  local label=$1 route=$2 profile=$3
  shift 3
  python3 -m webot_package.multirotor_webots --authority --mission "$route" \
    --profile "$profile" --log "$out/$label.jsonl" "$@"
}
flight baseline "$a/north.mission.json" "$e/mc-fixed.profile.json"
e3=(--experimental-speed --experimental-headroom --max-tilt-deg 25 --max-horizontal-accel 4.5)
north="$c/north-authority.mission.json"
orbit="$a/right30.mission.json"
rectangle="$e/earth-rectangle.mission.json"
flight H0 "$north" "$c/mc-5.profile.json" "${e3[@]}"
flight H1 "$north" "$d/h1.profile.json" "${e3[@]}"
flight H2 "$north" "$d/h2.profile.json" "${e3[@]}"
flight H2-orbit "$orbit" "$d/h2.profile.json" "${e3[@]}"
flight H3 "$north" "$d/h3.profile.json" "${e3[@]}"
flight H3-orbit "$orbit" "$d/h3.profile.json" "${e3[@]}" \
  --render --images "$out/images" --capture-at 45
flight H2-rectangle "$rectangle" "$d/h2.profile.json" "${e3[@]}"
flight H3-rectangle "$rectangle" "$d/h3.profile.json" "${e3[@]}"
flight H3-lower "$orbit" "$d/h3-lower.profile.json" "${e3[@]}"
flight cancelled "$north" "$d/h2.profile.json" "${e3[@]}" --mode realtime
# Interrupt the last run after reaching 5 m/s. The H3 orbit exits 1 at its corridor guard.
python3 tools/analysis/validate_mission_a4d.py "$out" --plots "$out/plots"
```

## Evidence and regressions

- [Headroom sweep and empirical prediction](plots/headroom-sweep.svg) · [H2 straight trim and braking](plots/H2-telemetry.svg) · [Cancellation](plots/cancelled-telemetry.svg)
- [H2 R30 actual path](plots/H2-orbit-path.svg) · [H3 R30 actual path](plots/H3-orbit-path.svg) · [H3 orbit rate-limit telemetry](plots/H3-orbit-telemetry.svg) · [H3 Webots viewport at 45 s](screenshots/H3-orbit.jpg)
- [Canonical rectangle trajectory](plots/H2-rectangle-path.svg) · [Canonical rectangle speed and joins](plots/H2-rectangle-telemetry.svg) · [4 m/s orbit trajectory](plots/H3-lower-path.svg)
- [Numerical summary with RMS/p95/max, saturation fractions, lifecycle, time and footprint bounds](runtime-summary.txt)

The reference, trim, guidance limiter state, driver commands and native position/velocity/attitude are recorded directly. Reference rotation slew requirements, GPS acceleration estimates, resistance predictions and clearance bounds are derived. Motor API targets are commands.

All **175 selected tests** passed, including the 169 A4c tests and six new headroom and lifecycle tests. The original A4a/A4c E0 northbound baseline reproduced all **10,568** tick objects exactly. Driver and ROS code were outside this change, so the earlier A4c waypoint runtime regression was not repeated. Production authority, the unified executor, fixed-wing, common geometry and SLAM were unchanged.

Modified [native guidance](../../src/webot_package/webot_package/multirotor_guidance.py) and [native launcher](../../src/webot_package/webot_package/multirotor_webots.py). Added [headroom tests](../../src/webot_package/test/test_multirotor_headroom.py), [analysis script](../../tools/analysis/validate_mission_a4d.py), [H1](h1.profile.json), [H2](h2.profile.json), [H3](h3.profile.json) and [H3 lower-speed](h3-lower.profile.json) execution profiles. This directory also contains the predeclared criteria, reference audit, report, runtime summary, 13 SVG diagnostics and one actual Webots viewport capture.

**Decision: Outcome B.** The demonstrated 5 m/s envelope covers the north straight and R65 rectangle at E3. Retain H3 as the experimental reference ceiling for the validated rectangle, and keep the E2 4 m/s fallback for R30-class geometry. Defer general A5 progression until an independently scoped guidance investigation resolves the measured vector-slew and lateral correction limitation or explicitly validates an A5 route subset with larger radii.
