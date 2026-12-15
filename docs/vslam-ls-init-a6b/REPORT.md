# LS-INIT-A6b · Three-second Mode 2 production handover

**PASS. Retain the three-second default.** The preserved cruise replay started at 15.000 m/s north, fused 28 XY observations and handed over at 6.011 s. Relative endpoint error on the common autonomous interval increased from 0.448 m with seven seconds of aiding to 0.464 m with three seconds. Visual estimation continued through the recording and the observed trajectory change did not indicate a material regression.

## Production configuration and preparation

`Initialization_aiding_duration_s` now defaults to 3.0 in the LocalSLAM parameter declaration and in the invalid-duration fallback. A search of production YAML, launch files and overrides found no competing default. The unchanged Mode 2 policy is `fixed_duration`. Existing explicit durations remain supported, including the seven-second experiment and ten-second overrides.

Modes 1 and 2 retain the shared uniform linear position fit over up to three seconds of causal XY history. The default acceptance policy requires a one-second span, five distinct valid observations and a newest observation at most 0.3 s old. Historical attitude still uses one second and the Mode 2 position-origin regression still uses two seconds. Fallback remains zero velocity. Mode 0 remains the production default initialization mode and keeps its legacy instant path. Initial covariance is unchanged.

The ADR now directs experiments to establish cruise altitude and approximately constant horizontal velocity before enable, preferably on a straight segment with at least three seconds of valid pre-enable navigation history. Fixed wing can initialize in cruise. Mode 1 enters autonomous estimation immediately after enable. Mode 2 uses three additional seconds of aiding by default. Acceleration and turning can bias the historical slope. The preparation guidance adds no runtime gate. [Updated ADR](../adr/localslam-three-mode-initialization.md)

## Replay and handover evidence

The experiment replayed the original 52.672 s FW-A6b.0 bag. LocalSLAM used the existing B4 laser profile, historical attitude and velocity initialization, original camera and AHRS calibration, covariance and process noise. External velocity, altitude, raw IMU fusion and GlobalSLAM were disabled. The observer selected the existing nominal 10 Hz ideal synthetic XY source from actual recorded payload AHRS truth. It selected navigation-aided initialization without a duration override, read the declared 3.0 s value from the live parameter service and stopped sending observations at the 6.000 s acquisition cutoff.

Enable and the reference epoch were both at 3.000 s. The fit used 31 observations over 2.992 s. The velocity diagnostic reported (0, 15.000, 0) m/s ENU and (14.979443, −0.000001, −0.785039) m/s in public body axes. Velocity covariance remained (0.0001, 0.0001, 0.0001) on the diagonal.

| Handover measure | Observed |
|---|---:|
| Acquisition cutoff | 6.000 s |
| Handover state time and reason | 6.011 s, `state_time_cutoff` |
| Received / fused XY observations | 60 / 28 |
| Last fused acquisition stamp | 5.904 s |
| Post-cutoff fusions | 0 |
| Readiness / degraded status | Ready / false |
| Public odom position at handover | (−0.012, 45.157, 0.001) m |
| Public body velocity at handover | (14.979, 0.008, −0.773) m/s |

The run published one reference epoch. Odometry between 5.979 and 6.011 s advanced 0.478 m and changed the body velocity vector by 0.003 m/s. This is consistent with continuous motion through handover. The observer sent no post-cutoff XY observations, and the estimator's acquisition-time cutoff remained active. There were 1,193 track packets after 6.000 s, with no observed reset or numerical failure.

## Matched comparison

All three estimates are evaluated at common timestamps in the existing registered payload AHRS odom frame. Startup covers 3.035–52.523 s. Relative displacement compares each trajectory to its own position at the evaluation epoch. No fitted transformation or scale was applied. All runs initialized close to the same 15 m/s payload velocity.

| Result | Updated Mode 1 | Updated Mode 2, 7 s | Updated Mode 2, 3 s |
|---|---:|---:|---:|
| Fused XY | 0 | 68 | 28 |
| Startup horizontal RMSE | 0.497 m | 0.392 m | 0.420 m |
| Startup vertical RMSE | 0.103 m | 0.099 m | 0.129 m |
| Startup 3D RMSE | 0.508 m | 0.405 m | 0.439 m |
| Absolute endpoint error | 0.650 m | 0.473 m | 0.516 m |
| Relative displacement RMSE from 10 s | 0.540 m | 0.407 m | 0.425 m |
| Relative endpoint error from 10 s | 0.643 m | 0.448 m | 0.464 m |
| Relative endpoint / truth distance from 10 s | 0.101% | 0.070% | 0.073% |
| Accepted visual updates | 1,514 | 1,231 | 1,261 |

For the three-second run alone, the autonomous evaluation from 6.000 to 52.523 s covered 697.845 m. Relative displacement RMSE was 0.449 m and relative endpoint displacement error was 0.513 m, or 0.0734% of truth distance. The common 10.000 s results above are the direct comparison with seven-second aiding. [Machine-readable results](validation.json)

This evidence supports the default for established straight cruise with ideal synthetic XY. It does not measure performance under sensor noise, acceleration or turns.

## Verification and Plot2

Ten focused LocalSLAM CTest suites passed. They cover legacy and historical initialization, historical XY and attitude, the new velocity-fit cases, covariance and odometry coordinates, external XY updates, handover, timing, camera calibration and range initialization. A ROS parameter check against separate production component instances returned 3.0 s with no override and preserved explicit 7.0 s and 10.0 s values.

Plot2 rendered actual camera images, tracked features and anchors, registered AHRS truth, estimated trajectory and local map. Its screenshot position-error label compares the latest values and the table uses time-matched estimates. [Aided at 4.584 s](aided-plot2.png) · [After handover at 6.648 s](handover-plot2.png) · [Terminal](terminal-plot2.png)

From the repository root, with the rebuilt workspace and desktop display:

```bash
ROS_DOMAIN_ID=117 HOLD_PLOT=1 bash docs/vslam-fw-a6a/replay.sh \
  .fw-a6b0-data/cruise-bag .ls-init-a6b-data/inspect 3 \
  --standard-images --navigation-aiding-default
```

The completed replay, parameter check, logs and visual profiles are under `.ls-init-a6b-data/`. The original bag and historical results remain in their previous locations.

Modified files are `src/localslam/src/parameters.cpp`, `docs/adr/localslam-three-mode-initialization.md`, `docs/vslam-fw-a6a/observe.py` and `.gitignore`. This report, analysis script, result JSON and three Plot2 screenshots are new in this directory. No new Webots flight was required.
