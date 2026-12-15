# VSLAM-FW-A3d-lite · Disturbed-motion validation and closure

**Outcome B · Documented operating-envelope limitation. FW-A3 is closed for synthetic aircraft motion within the demonstrated envelope. GO for FW-A4.** At 15 m/s, the fixed wing flew 850 m under moderate disturbances in 59.864 simulated seconds, including 42.864 seconds of sustained turbulence after the gust transient. The 10 m/s moderate and light configurations failed initialization. The 25 m/s moderate configuration exceeded its actual airspeed ceiling after 0.752 s of valid flight. These boundary rejections were reproduced in the frozen model. Interior commands of 12 and 24 m/s completed in model-only replay. Use the demonstrated 15 m/s Webots condition as the initial FW-A4 disturbed baseline.

[Acceptance rules](ACCEPTANCE.md) · [Runtime measurements and resolved manifests](runtime-summary.json) · [Envelope diagnostics](envelope-diagnostics.json) · [Atmospheric ADR](../adr/fixed-wing-wind-and-turbulence.md)

## Evidence and configuration

A7 supplied the common result, aircraft-origin motion analysis and calm speed sweep. A3b supplied constant-wind cases and steady turn limits. A3c supplied the deterministic gust and turbulence checks, nine Webots runs, byte-identical same-seed and legacy traces, and 240 historical test passes. The 15 m/s moderate R65 rectangle completed two laps in 110.720 s, with cross-track RMS/max of 2.546/9.237 m, altitude RMS/max of 0.906/3.319 m and minimum modeled stall ratio 1.664. No historical flights were repeated. [A7](../vslam-mission-a7/REPORT.md) · [A3b](../vslam-fw-a3b/REPORT.md) · [A3c](../vslam-fw-a3c/REPORT.md)

The existing 210 m northbound mission provided about 14 s at 15 m/s. The new V1 diagnostic fixture extends the same northbound alignment to 850 m between ENU north −425 and +425 m, at east 3 m and 45 m world-up. The existing audited extended Earth world has 500 m half-width, leaving 75 m from either endpoint to the declared edge and satisfying the native corridor and airframe allowance. The campaign used the same route for all speeds, with SLAM disabled and the unchanged 8 ms step. [Long route](north-long.mission.json)

The named `fw-default` aircraft and `fw-response-default` response were selected by default. The moderate resolved profile used seed 42, 4 m/s mean east wind, sigmas 0.45/0.45/0.22 m/s and correlation times 3/3/1.5 s in ENU. Its 1 m/s raised-cosine gust started at 7 s, held at the peak from 10 to 11 s and ended at 14 s. Both Webots logs contain identical raw forcing on their 95 shared ticks. The seed indexes forcing by simulation time. Aircraft at different speeds encounter it at different positions. The light fallback retained seed 42 and the default response.

## Campaign outcomes and validity

| Case | Profile and condition | Last committed time (s) | Outcome |
|---|---|---:|---|
| E1 | `fw-forward`, 15 m/s, moderate | 59.864 | Completed the directed final gate |
| E2 | `fw-a7-10`, 10 m/s, moderate | — | Initialization rejected at 9.301 m/s actual airspeed, below the 10 m/s floor and 1.20 modeled stall ratio |
| E2 fallback | `fw-a7-10`, 10 m/s, light | — | Initialization rejected at 9.645 m/s actual airspeed, below the 10 m/s floor |
| E3 | `fw-25`, 25 m/s, moderate | 0.752 | Step endpoint at 0.760 s rejected at 25.006 m/s actual airspeed, above the 25 m/s ceiling |

E2 and its fallback were rejected by native initialization preflight before starting Webots. Their 1.163 and 1.206 modeled stall ratios distinguish the moderate stall shortfall from the light airspeed-only shortfall. Both initialized with zero filtered advection, so the initial turbulence changed ambient-relative velocity immediately. The existing 10 m/s profile also caps actual airspeed at 10 m/s. E3 reached 18.785 m of committed geographical progress. Its rejected endpoint had modeled stall ratio 3.099, apparent alpha 0.939°, sideslip 0.093° and flight-path angle −0.317°. The failure was the upper airspeed guard. The diagnostic replay evaluated the same frozen equations and kept production protection active. Model-only interior replays at 12 and 24 m/s, with the existing 25 m/s global ceiling, completed in 76.080 and 36.592 s. Their evaluated stage airspeeds were 11.263–12.569 and 23.191–24.592 m/s respectively. These are feasible candidates under this exact realization and route in the model. Webots endpoint-speed validation remains limited to the E2 rejection and E3 prefix. [Diagnostic replay](envelope-diagnostics.json)

| Committed-state measure | E1 full | E3 valid prefix |
|---|---:|---:|
| Ticks | 7,484 | 95 |
| Actual airspeed range (m/s) | 14.230–15.579 | 24.188–24.978 |
| Ground-horizontal speed, mean ± spread (m/s) | 14.223 ± 0.502 | 24.979 ± 0.135 |
| Minimum northward ground speed (m/s) | 13.093 | 24.678 |
| Cross-track RMS / max (m) | 1.776 / 4.721 | 0.028 / 0.055 |
| Altitude RMS / max deviation (m) | 0.998 / 3.295 | 0.042 / 0.093 |
| Minimum modeled stall ratio | 1.778 | 3.020 |
| Maximum absolute bank (°) | 9.649 | 0.506 |
| Maximum absolute bank / model pitch rate (°/s) | 8.298 / 1.810 | 1.224 / 0.400 |
| Maximum absolute actual flight path / apparent alpha / sideslip (°) | 3.507 / 4.689 / 2.371 | 0.609 / 1.050 / 0.758 |

E1 passed the original whole-flight thresholds and the native corridor and validity guards. E3's valid prefix stayed inside them through the last committed tick. Across both logs, the maximum error in the air-plus-ambient-wind identity was 3.56 × 10⁻¹⁵ m/s and in reconstructing committed displacement from the reported midpoint ground velocity was 2.87 × 10⁻¹⁴ m. Supervisor read-back had zero position error and maximum orientation error below 6 × 10⁻¹⁶ rad. Only E1 completed, so the predeclared shared successful-flight window is unavailable.

## Gust transient and sustained turbulence

Windows were fixed before runtime. The gust-response window includes three seconds after the 14 s end of the pulse. The remaining interval contains mean wind and stochastic forcing. Values below are A7 kinematic derivatives of committed motion, with absolute p95 where shown and circular heading spread.

| Experiment and window | Vertical speed RMS / p95 (m/s) | Horizontal accel. RMS / p95 (m/s²) | Vertical accel. RMS / p95 (m/s²) | Roll / pitch / heading spread (°) | Body angular speed RMS / p95 / max (°/s) |
|---|---|---|---|---|---|
| E1 full | 0.370 / 0.807 | 0.772 / 1.457 | 0.290 / 0.635 | 3.730 / 0.968 / 3.916 | 4.162 / 7.213 / 8.410 |
| E1 pre-gust, 0–7 s | 0.223 / 0.419 | 0.707 / 1.167 | 0.259 / 0.485 | 3.023 / 0.334 / 2.142 | 3.501 / 6.022 / 6.319 |
| E1 gust and response, 7–17 s | 0.708 / 1.054 | 0.942 / 1.624 | 0.463 / 0.901 | 4.545 / 1.689 / 3.696 | 5.381 / 8.146 / 8.410 |
| E1 sustained, 17–59.864 s | 0.257 / 0.590 | 0.738 / 1.443 | 0.237 / 0.463 | 3.573 / 0.714 / 3.935 | 3.928 / 6.508 / 7.722 |
| E3 pre-gust prefix | 0.142 / 0.246 | 0.725 / 1.316 | 0.358 / 0.472 | 0.159 / 0.054 / 0.015 | 0.845 / 1.288 / 1.301 |

The gust-response window had 2.003 m altitude RMS and 3.295 m peak deviation. The 2 m reference criterion applies to the whole flight, and the transient value is reported separately. Sustained turbulence had 0.664 m altitude RMS and 1.339 m maximum deviation, with continued bank and heading motion through the end of the route. E3 ended before the gust. Its statistics describe a short initial prefix.

| Window | Raw / filtered fluctuation RMS (m/s) | Bank / flight-path bias RMS (°) | Ticks with response limits |
|---|---|---|---|
| E1 full | 0.775 / 0.711 | 2.592 / 0.771 | 376 / 7,484 (5.02%) |
| E1 pre-gust | 0.513 / 0.385 | 1.709 / 0.436 | 0 / 875 |
| E1 gust and response | 0.899 / 0.813 | 3.423 / 1.502 | 133 / 1,250 (10.64%) |
| E1 sustained | 0.779 / 0.726 | 2.484 / 0.523 | 243 / 5,359 (4.53%) |
| E3 pre-gust prefix | 0.781 / 0.358 | 0.912 / 0.352 | 0 / 95 |

E1 recorded 348 ticks with bank-bias limiting and 28 with flight-path-bias limiting. No advection-axis limits were logged. The native signal combines target amplitude clipping and per-step rate clipping under each component label. It measures synthetic response limits. A3c's same-seed ablation already showed the response reduced direct-advection horizontal acceleration RMS from 2.199 to 0.749 m/s² and vertical acceleration RMS from 1.093 to 0.416 m/s², while increasing body angular speed RMS from 2.396 to 4.220°/s.

[Long-straight attitude, vertical motion and response](long-straight.svg) · [Airspeed, ground speed and stall ratio](speed-and-margin.svg) · [30 Hz relative motion](relative-pose-30hz.svg)

## Time-aligned relative pose

A7 interpolates committed positions and quaternions on a uniform grid inside each valid contiguous span. Entries are RMS / p95 / maximum. E3's pair counts reflect its valid prefix. E2 yielded zero pose pairs.

| Case | Rate | Pairs | Translation (m) | Absolute vertical displacement (m) | Rotation (°) |
|---|---:|---:|---|---|---|
| E1 full | 15 Hz | 897 | 0.94908 / 1.00567 / 1.01900 | 0.02467 / 0.05421 / 0.07081 | 0.27736 / 0.48005 / 0.56022 |
| E1 full | 30 Hz | 1,795 | 0.47455 / 0.50275 / 0.50952 | 0.01233 / 0.02695 / 0.03545 | 0.13871 / 0.24098 / 0.28028 |
| E1 full | 60 Hz | 3,591 | 0.23728 / 0.25139 / 0.25477 | 0.00617 / 0.01346 / 0.01773 | 0.06936 / 0.12020 / 0.14016 |
| E3 prefix | 15 Hz | 11 | 1.66513 / 1.67568 / 1.67568 | 0.00912 / 0.01575 / 0.01575 | 0.05526 / 0.08527 / 0.08527 |
| E3 prefix | 30 Hz | 22 | 0.83257 / 0.83779 / 0.83790 | 0.00456 / 0.00762 / 0.00813 | 0.02765 / 0.04235 / 0.04293 |
| E3 prefix | 60 Hz | 45 | 0.41634 / 0.41894 / 0.41898 | 0.00235 / 0.00400 / 0.00427 | 0.01405 / 0.02140 / 0.02165 |

## Consolidated aircraft-origin baseline

Relative-pose columns show p95 translation in metres and rotation in degrees. Historical rectangles include commanded turns. Use the straight cases to assess disturbance motion without scheduled turns. Mean speed is horizontal ground speed and angular speed is body-angular RMS. [Historical metrics and plots](../vslam-fw-a3c/REPORT.md)

| Geometry and condition | Ground speed (m/s) | Angular speed (°/s) | 15 Hz m / ° | 30 Hz m / ° | 60 Hz m / ° |
|---|---:|---:|---|---|---|
| R65 rectangle, calm | 15.000 | 10.238 | 1.000 / 1.011 | 0.500 / 0.505 | 0.250 / 0.253 |
| R65 rectangle, 4 m/s mean east | 14.163 | 10.528 | 1.267 / 1.414 | 0.633 / 0.706 | 0.317 / 0.353 |
| R65 rectangle, moderate | 14.074 | 11.231 | 1.267 / 1.434 | 0.633 / 0.717 | 0.317 / 0.359 |
| 210 m straight, light | 14.826 | 1.443 | 0.999 / 0.178 | 0.500 / 0.088 | 0.250 / 0.044 |
| 210 m straight, moderate | 14.382 | 4.220 | 0.992 / 0.510 | 0.496 / 0.253 | 0.248 / 0.126 |
| 210 m straight, moderate, response disabled | 14.357 | 2.396 | 0.999 / 0.285 | 0.499 / 0.142 | 0.250 / 0.071 |
| 850 m straight, moderate at 15 m/s | 14.223 | 4.162 | 1.006 / 0.480 | 0.503 / 0.241 | 0.251 / 0.120 |
| 850 m straight, 10 m/s moderate and light | — | — | — | — | — |
| 850 m straight attempt, 25 m/s moderate prefix | 24.979 | 0.845 | 1.676 / 0.085 | 0.838 / 0.042 | 0.419 / 0.021 |

## Reproduce and change conditions

Run from the repository root with Webots access to a working display. The sandboxed display connection failed. The campaign used the existing desktop display after approval, with evidence written to `/tmp/fw-a3d-live`. The script records expected rejections as per-case exit statuses and preserves their diagnostic output.

```bash
out=$(mktemp -d)
bash docs/vslam-fw-a3d/reproduce.sh preflight "$out"
bash docs/vslam-fw-a3d/reproduce.sh flights "$out"
bash docs/vslam-fw-a3d/reproduce.sh analysis "$out"
```

The following variants use identical mission, aircraft and terrain inputs. All seven combinations were verified with dry-run in this slice. To execute an individual variant, omit its final `--dry-run`. The original operational commands also accept the same disturbance controls. [Unified guide](../guides/unified-mission-execution.md#fixed-wing-gusts-and-turbulence)

```bash
export PYTHONPATH="src/webot_package:${PYTHONPATH:-}" PYTHONDONTWRITEBYTECODE=1
out=$(mktemp -d)
inspect() {
  local name=$1
  shift
  python3 -m webot_package.mission_runner \
    --mission docs/vslam-fw-a3d/north-long.mission.json \
    --profile docs/contracts/examples/fw-forward.profile.json \
    --environment earth_aerial_a3d0_380_extended.wbt \
    --mode fast --no-rendering --log "$out/$name.jsonl" "$@"
}
inspect calm --dry-run
inspect constant --disturbance fw-wind-w2 --dry-run
inspect light --disturbance fw-disturbance-light --dry-run
inspect moderate --disturbance fw-disturbance-moderate --dry-run
inspect custom --disturbance docs/vslam-fw-a3c/custom-disturbance.json --dry-run
inspect seed123 --disturbance fw-disturbance-moderate --disturbance-seed 123 --dry-run
inspect disabled --disturbance fw-disturbance-moderate --disturbance-response disabled --dry-run
```

## Regression, integrity and deliverables

44 tests passed across `test_fixed_wing_disturbance.py`, `test_fixed_wing_wind.py`, `test_fixed_wing_webots_mission.py`, `test_mission_results.py` and `test_mission_motion.py`, under `src/webot_package/test/`. SHA-256 comparisons covered the production Python package, world files and all named disturbance and response resources against their pre-slice bytes. The historical 240-test result is inherited from A3c.

Files created under `docs/vslam-fw-a3d/` are `REPORT.md`, `ACCEPTANCE.md`, `north-long.mission.json`, `reproduce.sh`, `runtime-summary.json`, `envelope-diagnostics.json`, `long-straight.svg`, `speed-and-margin.svg` and `relative-pose-30hz.svg`. The offline scripts are `tools/analysis/validate_fw_a3d_motion.py` and `tools/analysis/diagnose_fw_a3d_envelope.py`. The existing `docs/adr/fixed-wing-wind-and-turbulence.md` records closure and the FW-A4 handoff.

## Closure and FW-A4 handoff

Close FW-A3 with Outcome B. Sustained 15 m/s motion is coherent, reproducible under the inherited A3c configuration semantics, and useful for developing synthetic observations. The exact 10 and 25 m/s moderate conditions expose existing actual airspeed limits. The light fallback also rules out the tested 10 m/s condition. Interior model-only results establish candidate excursions with airspeed headroom for this realization. The demanding R65 combination still fails the existing mean-wind bank reserve screen.

The response is phenomenological and uncalibrated against a real aircraft. The turbulence is time-indexed and spatially uniform. Relative-pose metrics describe the aircraft origin, and A7 accelerations are differentiated kinematics. Camera, AHRS, rangefinder and estimator behavior require their own validation, including any use of derived acceleration as a synthetic IMU input.

**GO for FW-A4 · Independent rigid and stabilized SLAM payload.** The monocular camera, AHRS and laser rangefinder must share fixed internal transformations and derive observations from one coherent actual payload pose. The rigid mode attaches the complete payload to the aircraft. The stabilized mode varies the aircraft-to-payload transform while preserving the fixed transforms among the sensors. The design should support eventual reuse on multirotor. This deliverable is the aircraft-motion baseline for that work.
