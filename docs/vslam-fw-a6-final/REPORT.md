# FW-A6-FINAL · Fixed-wing LocalSLAM under atmospheric disturbances

**Outcome B.** Both configurations completed the matched disturbed flight with verified aircraft, sensor and initialization behavior, and both kept visual tracking through the turns. LocalSLAM nevertheless produced single-step estimated position jumps of 59.89 m rigid and 65.68 m stabilized while the payload moved about 0.39 m. The fixed-wing simulation implementation can be closed after Plot2 review. Integrated LocalSLAM accuracy under disturbed turning and terrain revisits remains an estimator research limitation.


## Configuration and aircraft feasibility

The two runs used the same two-lap rounded rectangle with 65 m radii, a nominal 15 m/s airspeed and 80 m world ENU Z in the existing extended textured Earth world. The rectangle vertices were (−170, −130), (170, −130), (170, 130) and (−170, 130) m. Compiled path length was 2,176.814 m. Its eastbound initial straight provided continuous cruise for initialization before the first arc. The launcher and disturbed-model preflights completed with the specified radius. The predictor completed both laps in 156.136 s, maintained positive ground speed of 10.545–19.231 m/s, reported minimum stall ratio 1.679 and reached 34.737° maximum modeled state bank. Native committed distance progression advanced throughout the flight. The first arc began at 11.984 s, and the second lap began at 78.696 s. [Mission](mission.json) · [Model-only feasibility result](feasibility.json)

Bounding the surrounding terrain collision-grid vertices at each aircraft and AHRS origin gave 62.848–68.069 m aircraft AGL for both runs. Rigid AHRS AGL was 62.289–67.563 m and stabilized AHRS AGL was 62.286–67.554 m. This terrain-height check is separate from the valid laser slant measurements, which reached 81.42 m rigid and 67.54 m stabilized. The route stayed inside the existing grid.

The fixed mean wind vector was (2.828427, 2.828427, 0) m/s in ENU, 4 m/s toward northeast. Each cardinal straight experienced simultaneous longitudinal and lateral components. The moderate disturbance retained the existing east/up gust of (0.8, 0, 0.6) m/s beginning at 7 s, with 3 s rise, 1 s hold and 3 s decay. The Gauss–Markov turbulence used per-axis σ of (0.45, 0.45, 0.22) m/s and time constants of (3, 3, 1.5) s, sampled on the existing 50 ms lattice with seed 42. Disturbance SHA-256 is `615297ff0e4688d5fc592adff43e9a44e86fa3c29f09adcc6e377f18c5e10de5`. [Disturbance configuration](disturbance.json)

Both used the existing `fw-response-default` with time constants of 0.65 s for translation and 0.55 s for attitude, 2.5 m/s advection limit, 2 m/s² advection rate limit, and 6° bank, 3° flight-path and 10°/s attitude bounds. Its resolved gains, limits and hash are recorded in both manifests. The only experimental variable was mount mode. The common 400 × 240 camera, independent AHRS, raw IMU with nominal MEMS configuration and seed 42, and laser were preserved. The approximate mount tracked aircraft heading with its existing 0.2 s response, 90°/s slew bound and 35° travel bound. Neither mount reached its configured limiter.

## Aircraft parity, acquisition and preparation

Both Webots flights completed at 156.136 s. The 19,518 committed rows matched exactly in aircraft ENU position and orientation, model and ground velocity, guidance commands, disturbance realization and response, segment and lap progression, and terminal state. This direct comparison excludes mount-dependent payload poses, sensor observations and diagnostic truth. The body and payload traverse the same two-lap mission with mount-dependent camera and AHRS motion.

The complete MCAP-to-native check verified exact message semantics on both flights, including RGB pixels, CameraInfo, AHRS, gyro and specific force, laser validity, static TF, clock and actual pose read-back. Each bag contained 4,879 images and matching CameraInfo, 19,517 AHRS observations, 19,516 raw IMU observations and 3,903 valid lasers. Camera, AHRS/raw IMU and laser ran at 31.25, 125 and 25 Hz. The centered IMU kept its prior-tick reference stamp and appeared 8 ms later, at the committed availability tick. No native acquisition gaps, duplicated header times, invalid laser observations or message-to-pose timestamp discrepancies were found. All actual payload pose and beam read-back residuals remained below 3 × 10⁻¹³ in the recorded SI fields.

Before 4.000 s, each flight had 124 valid images, 499 valid AHRS samples and 99 valid lasers. Over the three-second history interval, mean aircraft ground velocity was (17.682, −0.429, 0.078) m/s ENU and the maximum vector deviation from its mean was 0.713 m/s. This was established approximately eastbound cruise with modeled turbulence active. The scheduled 7.000 s acquisition cutoff preceded the first turn by 4.984 s.

LocalSLAM used the existing historical B4 laser profile, authoritative CameraInfo, dedicated AHRS and default three-second Mode 2 aiding configuration. Its original covariance and process noise remained in effect. The observer supplied causal 10 Hz ideal synthetic XY from each run's actual AHRS, retaining native acquisition timestamps and a separate evaluation-truth stream. Auxiliary altitude, external velocity, raw IMU fusion and GlobalSLAM were disabled. Mode 2's actual initialization and handover are evaluated below.

## Initialization and handover

Both production runs enabled and established their sole estimator reference at 4.000 s. C1 historical velocity fitted 31 causal observations covering 3.000 s. Rigid initialized to (17.730, −0.465, 0) m/s ENU and stabilized initialized to (17.731, −0.464, 0) m/s. The fit spans the requested history and the ENU up component follows the existing horizontal-only initialization assumption. Both modes kept velocity covariance diagonal (0.0001, 0.0001, 0.0001).

The default 3.0 s Mode 2 duration resolved without an explicit override. Both applied the 7.000 s acquisition cutoff, fused 28 XY observations, last fused at 6.904 s, and completed handover at 7.011 s with `state_time_cutoff`, readiness true and degraded false. There were no post-cutoff XY transmissions or fusions and no new reference. The initializer and handover occurred on segment 0 before either aircraft entered its first rounded turn.

## Matched motion and LocalSLAM assessment

The comparison uses each payload's own registered AHRS ground truth. The common startup-inclusive interval is 4.035–155.995 s, and the autonomous interval is 7.000–155.995 s. Interpolation uses actual acquisition stamps on a common 32 ms grid with explicit endpoints. Relative displacement subtracts each trajectory's position at the cutoff. No trajectory fit or scale adjustment was applied.

| Quantity | Rigid | Approximately stabilized |
|---|---:|---:|
| Aircraft terminal / parity | Complete / exact | Complete / exact |
| Payload roll RMS / absolute p95 | 11.88° / 25.74° | 1.07° / 2.24° |
| Payload pitch RMS / absolute p95 | 3.12° / 4.31° | 0.09° / 0.18° |
| Payload tilt RMS | 12.28° | 1.08° |
| Payload angular speed RMS / p95 | 9.93 / 22.22 °/s | 8.32 / 18.15 °/s |
| Camera rotation RMS / p95 at acquisition | 0.318° / 0.711° | 0.266° / 0.583° |
| Camera translation RMS at acquisition | 0.457 m | 0.457 m |
| Mount peak relative travel / slew | 0° / 0 °/s | 34.70° / 18.88 °/s |
| Valid laser observations | 3,903 / 3,903 | 3,903 / 3,903 |
| Initial body-velocity error | 0.670 m/s | 0.671 m/s |
| Accepted visual updates | 3,957 | 4,039 |
| Peak tracked features / active anchors | 127 / 54 | 131 / 54 |
| Peak published landmarks | 177 | 181 |
| Largest gap between matched packets | 0.160 s | 0.224 s |
| Startup horizontal / vertical / 3D RMSE | 50.65 / 7.14 / 51.15 m | 57.49 / 1.37 / 57.50 m |
| Absolute terminal position error | 84.05 m | 94.32 m |
| Estimated / actual startup path length | 2,241.07 / 2,110.69 m | 2,223.55 / 2,110.35 m |
| Absolute position error at aiding cutoff | 0.46 m | 0.19 m |
| Autonomous relative displacement RMSE | 51.56 m | 58.06 m |
| Autonomous relative endpoint error | 83.93 m | 94.29 m |
| Autonomous normalized relative endpoint drift | 4.08% | 4.58% |
| Autonomous body velocity RMSE | 1.53 m/s | 1.41 m/s |

| Native mission window | Rigid 3D RMSE / matched packets | Stabilized 3D RMSE / matched packets |
|---|---:|---:|
| Straight | 51.74 m / 2,410 | 58.25 m / 2,515 |
| Arc | 50.20 m / 1,548 | 56.29 m / 1,524 |
| Lap 1 | 27.28 m / 2,034 | 28.79 m / 2,020 |
| Lap 2 | 66.53 m / 1,924 | 75.51 m / 2,019 |

The estimator showed abrupt jumps in both runs at nearly identical route times. During lap 1's second arc, the largest steps were 45.65 m rigid at 31.619 s and 35.84 m stabilized at 31.611 s, versus about 0.38 m of truth displacement. On lap 2, 59.89 m rigid at 110.667 s and 65.68 m stabilized at 110.675 s occurred just after the native progression switched to a straight segment. Truth advanced about 0.39 m in the same 32 ms intervals. Logs showed no numerical failure or estimator reset, and matched feature packets continued. The evidence locates the limitation in estimated position continuity and does not establish which LocalSLAM measurement or landmark association caused it. Lap-wise drift provides no evidence of loop closure.

Approximate stabilization reduced tilt RMS by 91% and angular-speed RMS by 16%, with slightly more accepted visual updates and markedly lower vertical RMSE. Horizontal RMSE and terminal 3D error increased. The two runs therefore show a camera-motion benefit without a general trajectory-accuracy gain. Neither run exhibited a sustained feature-tracking outage. Rigid odometry extended to 156.011 s and stabilized odometry to 155.995 s. The independent replay observer counted 4,854 of 4,879 rigid images and all 4,879 stabilized images. The 25 absent rigid observer stamps spanned 0.032–0.800 s, before enable. All 3,959 rigid and 4,040 stabilized track packets had a corresponding received camera stamp. The native acquisition and MCAP records contained all images.

[Pose and error diagnostics](motion-and-estimation.svg) · [Matched trajectory plots](paths.svg) · [Machine-readable validation and per-segment results](validation.json)

## Visual evidence and reproduction

| Phase | Rigid | Approximately stabilized |
|---|---|---|
| Aided convergence | [5.216 s](rigid-aided.png) | [5.392 s](stabilized-aided.png) |
| Autonomous initial straight | [9.376 s](rigid-straight.png) | [9.352 s](stabilized-straight.png) |
| First banked turn | [15.592 s](rigid-turn.png) | [15.560 s](stabilized-turn.png) |
| Second lap | [95.184 s](rigid-second-lap.png) | [95.080 s](stabilized-second-lap.png) |
| Terminal view | [Rigid](rigid-terminal.png) | [Stabilized](stabilized-terminal.png) |

The desktop screenshots show actual camera frames and matched estimator features and anchors alongside the public estimate, registered AHRS truth and landmark map. The Plot2 latest-value error is asynchronous. The report's numerical comparisons use matched times. The two primary Webots executions recorded native measurements and ROS bags, and each was replayed once with LocalSLAM and Plot2. The [interactive guide](GUIDE.md) includes the executed replay workflow and a statically checked combined live workflow. The live combined workflow was not run as an additional flight campaign.

Persistent native JSONL, timestamped images, full MCAP bags, resolved manifests, per-stream verification, simulator logs, and all estimator event and visual profiling logs are in `.fw-a6-final-data/rigid` and `.fw-a6-final-data/stabilized`. The manifest retains effective aircraft, payload, disturbance, disturbance-response, sensor and IMU configurations and hashes. Versioned inputs are [mission.json](mission.json) and [disturbance.json](disturbance.json).

The focused regression selection passed 82 Python cases for fixed-wing mission execution, wind and disturbance determinism, payload, sensor acquisition, launch and ROS conversion. Ten LocalSLAM suites passed for initialization, handover, XY, timing, odometry, camera and range. The Plot2 suite passed.

Files added here are the mission and disturbance JSON, capture and feasibility scripts, model-only result JSON, assessment script, validation JSON, SVG plots, screenshots, guide and report. The existing A6a experiment replay shell script gained a live-capture mount selector. The ignore rule excludes the persistent experiment directory from Git. Production estimator and aircraft source were not modified in this slice.
