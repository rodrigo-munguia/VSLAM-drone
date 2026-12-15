# LS-INIT-A6 · Historical attitude and velocity initialization

## Existing initialization

Mode 0 initializes through `EKF::system_init` and establishes its heading from the legacy path. Modes 1 and 2 use the same C1 historical attitude initializer in `EKFslam::try_historical_c1_system_init`. It derives the epoch from the historical attitude result, then the EKF assigns the estimated orientation while the Euler initializer sets velocity to zero and applies the existing covariance.

The ROS external XY callback validates finite positions and acquisition stamps. Before this change its history hook accepted Mode 2 only. The buffer retains three seconds and at most 128 observations in timestamp order, replacing exact duplicate timestamps. Mode 2's origin regression uses two seconds by default, five samples, 0.5 s coverage and 0.3 s freshness. Its existing weighted linear regression computes a slope for evaluating the intercept, but only the intercept leaves the origin helper. Its single-sample fallback can establish an origin and has insufficient information for estimating velocity. The Mode 2-specific enqueue guard is separate from the history hook.

## Window selection

The seeded study evaluated 300 realizations per rate, noise and window combination at 5, 10 and 20 Hz. Position noise used independent 0.2, 0.5, 1 and 2 m per-axis standard deviations, plus an AR(1) comparison at 10 Hz with lag-one correlation 0.85. The analytical uniform-weight per-axis uncertainty is `σp/sqrt(sum((ti−mean(t))²))` for the actual timestamp set. The supplied continuous approximation `sqrt(12/N) σp/T` describes the same dependence. The machine-readable study includes per-axis bias and RMSE, horizontal p95, residual RMS, fallback rates and deterministic motion cases.

At 10 Hz and 1 m independent position noise, horizontal RMSE was 1.304, 0.496 and 0.287 m/s for 1, 2 and 3 s uniform windows. With correlated error the same results were 1.861, 1.073 and 0.692 m/s. The existing exponential recency weighting yielded 1.367, 0.509 and 0.299 m/s for the independent case. Noiseless stationary and signed combined horizontal motion up to 25 m/s recovered the exact slope to numerical precision.

The greater noise rejection trades off against terminal velocity bias. With 2 m/s² acceleration or braking, the uniform history produced 1, 2 and 3 m/s error, consistent with `−aT/2` for acceleration. A 15 m/s turn at 0.2 rad/s gave 1.50, 2.99 and 4.46 m/s error. Start and stop cases also accumulated greater error in the longer window. Recency weighting reduced lag in those cases, and the three-second uniform fit was selected for stable pre-enable preparation. The standalone duration comparison allowed 0.5 s coverage to characterize short histories. Production requires at least one second, five samples by default and a latest sample within the existing 0.3 s age default. This supports shorter-than-three-second histories with adequate coverage.

[Study plots](regression.svg) · [Regression results](regression.json)

## Production change and initial-state check

Modes 1 and 2 collect XY through the existing history hook and use a common fit. The application still enqueues live XY only in Mode 2, and its origin regression is unchanged. The velocity fit sorts timestamps, replaces duplicates, excludes future entries and rejects nonfinite positions, stale spans and failed fits. It centers timestamps at the initialization epoch and positions at the oldest sample before calling the existing weighted regression with unit weights. The fit reports residuals and an independent-noise slope uncertainty. Neither is fed into the EKF covariance.

The Euler state propagates position using `R_body_to_nav × x[10:12]`. For these C1 modes the conversion is `v_body_internal = R_nav_to_body × (east, −north, 0)` using the initialized attitude. The existing public odometry basis conversion flips internal body Y and Z. Nonzero body Z is appropriate at pitch even with zero geographical vertical velocity. Navigation positions must represent the physical state reference point, the dedicated AHRS origin in these recordings. No navigation lever-arm model or aircraft-type branch was introduced.

The launch observer selected the first committed payload AHRS observation in each 100 ms simulation bin, retaining actual acquisition stamps and ENU XY. E1 sent synthetic XY only before 3.000 s. E3 retained the existing A6b.1a seven-second fixed-duration schedule and original XY noise covariance. Published aiding and evaluation truth remained separate. The cruise bag and historical outputs were reused as recorded.

Both updated modes initialized at 3.000 s at internal position (0, 0, 0) m and internal roll, pitch, yaw near (0, 0.05236, −1.57080) rad. The actual pre-propagation diagnostics recorded (0, 15, 0) m/s ENU, approximately (14.979443, 0.000001, +0.785039) m/s internal body and (14.979443, −0.000001, −0.785039) m/s public body. Actual payload public body speed from adjacent committed truth poses was (14.979443, 0, −0.785039) m/s. The E1 fit used 30 timestamps from 0.008 to 2.904 s. E3 used 31 timestamps through 3.000 s. Each had residuals below diagnostic print precision. The velocity covariance diagonal was (0.0001, 0.0001, 0.0001) in both modes and the deterministic tests verified parity of the complete initial covariance and the nonvelocity state. The primary full replays used the same initialized states. The immediate diagnostic was validated in short repeats after replacing a publication-gated snapshot with a nonmutating state copy.

The preserved multirotor bag was also replayed without navigation history. Historical attitude initialized and the velocity diagnostic explicitly reported `zero_velocity_fallback` with `no_causal_samples`. The same fallback applies when timestamps or regression support are inadequate.

## Four-run comparison

**Outcome A.** Historical navigation velocity initialized both shared C1 modes and the estimator continued visual operation. E1 started close to cruise velocity and removed most of E0's startup along-track deficit. E3 also improved absolute startup accuracy relative to E2. E2 retained the smaller post-10 s relative endpoint error of the two Mode 2 runs.

Startup evaluation covers 3.035–52.539 s for all four outputs, using 742.56 m of interpolated AHRS truth in the common public odom frame. The autonomous interval starts at exactly 10.000 s and uses 638.085 m of truth. Relative displacement subtracts each trajectory's own 10.000 s position, without any rotation or scale fit.

| Run | Configuration | Initial velocity error | Horizontal / vertical / 3D RMSE | Endpoint along / cross error | Estimated distance |
|---|---|---:|---:|---:|---:|
| E0 | Original Mode 1 | 15.000 m/s | 17.149 / 0.446 / 17.154 m | −17.874 / +0.079 m | 725.262 m |
| E1 | Updated Mode 1 | <0.001 m/s | 0.497 / 0.103 / 0.508 m | −0.645 / +0.029 m | 741.940 m |
| E2 | Original Mode 2 | 15.000 m/s | 1.148 / 0.585 / 1.288 m | +0.013 / +0.053 m | 743.151 m |
| E3 | Updated Mode 2 | <0.001 m/s | 0.392 / 0.099 / 0.405 m | −0.451 / +0.139 m | 742.138 m |

| Run | Initialization velocity RMSE / maximum | Position error at 10 s | Absolute terminal error | Relative RMSE / endpoint | Relative along / cross drift |
|---|---:|---:|---:|---:|---:|
| E0 | 6.320 / 15.000 m/s | 16.261 m | 17.878 m | 1.492 / 1.622 m | −1.618 / +0.094 m |
| E1 | 0.018 / 0.042 m/s | 0.023 m | 0.650 m | 0.540 / 0.644 m | −0.640 / +0.044 m |
| E2 | 5.219 / 15.000 m/s | 0.708 m | 0.604 m | 0.222 / 0.136 m | +0.083 / +0.033 m |
| E3 | 0.019 / 0.038 m/s | 0.046 m | 0.472 m | 0.407 / 0.446 m | −0.429 / +0.122 m |

Autonomous relative endpoint errors were 0.254%, 0.101%, 0.021% and 0.070% of truth distance. Autonomous velocity RMSE was 0.121, 0.033, 0.058 and 0.029 m/s. The velocity errors at exactly 10 s and the full comparison are in the [validation summary](validation.json) and [diagnostic plots](estimator.svg).

E1 sent no external XY measurements at or after enable and the Mode 2 update gate remained inactive. In E3 the cutoff was 10.000 s and the existing state-time handover fired at 10.011 s with readiness true and degraded false. The component received 100 XY observations, fused 68, and recorded 9.904 s as the last fused stamp. The adapter sent none after cutoff. The state advanced 0.480 m and changed body speed vector by 0.004 m/s over the odometry samples bracketing handover. The reference epoch remained single and continuous.

All four runs first published a matched-feature packet at 3.168 s. Accepted visual updates were 1,228, 1,514, 1,364 and 1,231 respectively. Feature peaks were 119, 110, 110 and 110. Anchor peaks were 54, 54, 55 and 54, and all reached 160 published landmarks. The visual profiling records do not carry the acquisition stamp of each acceptance, so the first matched-feature timestamp is reported separately. Differences in counts do not establish map quality. Each run sustained visual operation without an observed epoch reset.

## Plot2, files and verification

- E1 visual evidence. [After initialization](E1-initial-plot2.png) · [Near 10 s](E1-cutoff-plot2.png) · [Terminal](E1-plot2.png)
- E3 visual evidence. [After initialization](E3-initial-plot2.png) · [Near handover](E3-cutoff-plot2.png) · [Terminal](E3-plot2.png)

The [replay guide](GUIDE.md) provides the tested CLI workflow. Persistent per-run component logs, event JSONL, visual CSV, short replay screenshots and initial-state diagnostics are in `.ls-init-a6-data/`. No new Webots capture was made. The original recordings and baseline outputs remain in their existing locations.

Production changes are the new `historical_external_velocity.hpp`, the shared C1 state assignment in `ekf.hpp` and `ekf.cpp`, and collection and diagnostics in `localslam_component.cpp`. Deterministic cases extend `test_historical_external_xy_a3.cpp` and `test_init_mode_c1_a2.cpp`. The experiment observer provides a pre-enable-only option, and the existing replay script provides optional bounded playback. The initialization ADR, data-directory ignore rule, replay script, study, estimator assessment and their generated evidence complete this slice.

Ten focused LocalSLAM test suites passed, covering the new deterministic cases, legacy and historical initialization, covariance and odometry conversion, external XY history and updates, Mode 2 handover, timing, camera calibration and range-assisted initialization.

The next decision is user visual review of the two updated Plot2 runs. This straight, ideal-aiding experiment does not establish the accuracy of the velocity fit during nonconstant motion or its covariance consistency.
