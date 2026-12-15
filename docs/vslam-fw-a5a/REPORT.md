# FW-A5a · Native Webots payload sensor recording

**Outcome A. GO for FW-A5b.** Webots recorded actual camera frames, dedicated payload orientation and beam ranges on three fixed-wing flights. The native gyro and accelerometer were unsuitable on the Supervisor-driven aircraft. Both raw inertial channels use the validated centered pose source with explicit `kinematic_ideal` provenance and 8 ms availability delay. Nominal MEMS bias, random walk and white measurement noise are the raw IMU default. Enabling sensors and changing the mount left the relevant aircraft and payload states exactly equal to their A4c references.

[Native measurement contract](../contracts/slam-payload-sensors-v1.md) · [Acceptance](ACCEPTANCE.md) · [Machine-readable evidence](sensor-validation.json) · [Inertial diagnostics](inertial-motion.svg)

## Attachment and acquisition

The existing `B → M → adjustable Q → P` scene owns the complete assembly. A native Camera sits below C with local quaternion `[0.5,-0.5,0.5,0.5]`, so device forward maps to C+Z. A noiseless InertialUnit at A reports active XYZW from payload FLU to ENU. The laser DistanceSensor at L uses its native +X beam. A, P and the raw IMU reference I coincide. The aircraft model remains the fixed-wing attitude source. The future physical multirotor must preserve its aircraft AHRS and use a separate payload AHRS.

The camera retains 400 × 240, 1.57 rad horizontal FOV, 0.2 m near, 500 m far and native BGRA8. It writes actual RGB PNGs. The level fixture target had red at (242,164.5), green at (157,164.5) and blue at (242,79), matching the expected asymmetric projection. Across the level, banked, pitched and combined-axis images, all 12 target centroids matched projection from that tick’s actual C pose within 0.490 px. A4c inspection glyphs are absent from sensor scenes. The single-ray native laser uses identity metres, zero noise and a zero-radius rendered spot. It retains the TFA300-L-inspired 0.1–150 m interval. At maximum distance Webots returns the same sentinel as no hit, so the exclusive upper bound yields explicit `no_hit_or_at_limit` and null measurement. The fixture measured 9.420 m level and 9.48038 m oblique, with the far and near cases returning 150 and 0.030 m. The range is along the actual beam. Fully calibrated intrinsics, all-FOV occlusion screening and estimator-facing CameraInfo remain A5b work. [Webots laser semantics](https://github.com/cyberbotics/webots/blob/R2025a/docs/reference/distancesensor.md)

The existing Supervisor steps exactly once and verifies read-back before sensor recording. Camera, AHRS and laser read on 32, 8 and 40 ms ticks, respectively, corresponding to 31.25, 125 and 25 Hz under the measured schedule. Camera acquisition requires rendering, and fast rendered mode was used. Inertial-only validation used fast no-rendering. Realtime support follows the same sequence; realtime sensor throughput was outside the measured campaign. Device timestamps are inferred from the verified enable/step schedule. The raw IMU has its own configurable period, with the centered reference tagged at tick k and available at k+1. Missing startup and terminal derivative support yields no measurement at those endpoints.

## Native IMU probe and validated fallback

The prescribed Webots fixture exercised level, roll, pitch, yaw and a nested mount under rotation. It also exercised constant velocity, quadratic translation, angular lever acceleration, free-fall-equivalent translation and stationary tilt. The native gyro logged zero at 0.6 rad/s roll and the native accelerometer was nonfinite even for stationary and known acceleration cases. Webots warned that both devices require physics for reliable output. Its InertialUnit still tracked actual A, confirming why orientation alone cannot validate raw channels. The fixture instantiates both devices for diagnosis. Enabled flight recordings omit the invalid native channels.

The gyro takes the shortest SO(3) log across actual I poses at k−1 and k+1, divides by 16 ms, and maps the result from I₋ into center I. The accelerometer differences actual I-origin positions twice on the 8 ms lattice and rotates `a_W − g_W` into center I. The configured `g=9.81 m/s²` points down in ENU. The 0.58 m mounting lever moves with the payload, so this model sees its acceleration. Neither source smooths the motion. The discrete derivative can amplify noise or discontinuities and does not represent structural high-frequency modes. In the 450-tick fixture, maximum analytic probe residuals were 1.22 × 10⁻¹³ rad/s and 4.01 × 10⁻⁷ m/s². The main flight analysis independently recomputed reference angular rate and force from the committed sequence, with maximum numerical discrepancies below 2.1 × 10⁻¹⁴ rad/s and 2.2 × 10⁻¹³ m/s². The prescribed fixture, rather than agreement between stencils on the same trace, anchors absolute correctness.

## Commercial references and selected profiles

| Manufacturer reference | Gyro noise density | Accel noise density | Offset reference |
|---|---:|---:|---|
| TDK ICM-42688-P | 0.0028 °/s/√Hz ≈ 4.89 × 10⁻⁵ rad/s/√Hz | 70 µg/√Hz from rev. 1.6 highlights ≈ 0.000687 m/s²/√Hz | Treat tolerance separately from residual simulation sigma |
| Bosch BMI088 | 0.014 °/s/√Hz ≈ 2.44 × 10⁻⁴ rad/s/√Hz | 175 µg/√Hz ≈ 0.00172 m/s²/√Hz | Typical lifetime ±1 °/s and ±20 mg |
| TDK ICM-20689, obsolete | 0.006 °/s/√Hz ≈ 1.05 × 10⁻⁴ rad/s/√Hz | 150 µg/√Hz ≈ 0.00147 m/s²/√Hz | Historical drone-class comparison |

The accelerometer conversion uses standard gravity 9.80665 m/s². TDK rev. 1.6's highlights give 70 µg/√Hz. The searchable datasheet table for initial tolerances was unavailable through the targeted page lookup, so the simulation does not rely on those values. These references inform the white-noise scale. After-calibration residual means/sigmas and time-varying diffusion are provisional assumptions. An Allan-deviation characterization would be needed to identify random walk empirically. [ICM-42688-P datasheet](https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/ds-000347-icm-42688-p-v1.6.pdf) · [Bosch BMI088](https://www.bosch-sensortec.com/en/products/motion-sensors/imus/bmi088) · [TDK ICM-20689](https://product.tdk.com/en/search/sensor/mortion-inertial/imu/info?part_no=ICM-20689)

| Profile | Initial sigma gyro (°/s) / accel (m/s²) | White density gyro / accel in SI per √Hz | Bias walk gyro / accel in SI per √s |
|---|---|---|---|
| `imu-ideal` | 0 / 0 | 0 / 0 | 0 / 0 |
| `imu-mems-low-noise` | 0.05 / 0.02 | 0.00005 / 0.0007 | 0.000005 / 0.00005 |
| `imu-mems-nominal` | 0.20 / 0.08 | 0.00025 / 0.002 | 0.00002 / 0.0003 |
| `imu-mems-demanding` | 0.50 / 0.20 | 0.001 / 0.01 | 0.0001 / 0.0015 |

The process samples independent per-axis initial bias once as authored mean plus Gaussian sigma. Bias increment standard deviation scales with √Δt. Per-acquisition white standard deviation scales with 1/√Δt. At 125 Hz nominal values are 0.002795 rad/s (0.1601°/s) and 0.022361 m/s² per axis. The gyro initial sigma of 0.20°/s is 0.003490659 rad/s. Bias and white increments use dedicated seed-derived streams, unrelated to atmospheric seed or camera scheduling. The nominal profiles use default IMU seed 42. The comparison to commercial one-sided densities is approximate, without an explicit hardware filter model. [Kalibr noise model](https://github.com/ethz-asl/kalibr/wiki/IMU-Noise-Model)

## Flight campaign and measurement evidence

| Case | Measurement setup | Complete time | Camera / AHRS / IMU / laser |
|---|---|---:|---|
| E1 | Calm short straight, rigid, explicitly ideal | 14.000 s | 437 / 1,750 / 1,749 / 350 |
| E2 | Moderate 850 m straight, rigid, default nominal | 59.864 s | 1,870 / 7,483 / 7,482 / 1,496 |
| E3 | Same 850 m straight, following-heading approximate, default nominal | 59.864 s | 1,870 / 7,483 / 7,482 / 1,496 |

Both moderate runs used seed 42 atmosphere and existing 15 m/s aircraft and response settings. E2 and E3 preserve every underlying aircraft/payload record versus their respective A4c runs with only the new sensor fields stripped. Aircraft records also match exactly across E2 and E3. E1 and the separate short inertial-only pair preserve identical body and payload states. Approximate wall times were 13, 51 and 55 s, respectively, with render and PNG storage included. The primary validation kept estimators disabled.

| Metric | E2 rigid | E3 approximate |
|---|---:|---:|
| AHRS roll / pitch / heading spread (°) | 3.730 / 0.967 / 3.916 | 0.635 / 0.097 / 3.937 |
| Ideal gyro angular speed RMS / p95 (rad/s) | 0.07264 / 0.12590 | 0.04497 / 0.08696 |
| Corrupted gyro angular speed RMS (rad/s) | 0.07301 | 0.04574 |
| Ideal / corrupted specific-force norm RMS (m/s²) | 9.84747 / 9.77617 | 9.84712 / 9.77857 |
| Mean valid laser slant range (m) | 29.3410 | 29.2362 |
| Camera-origin relative translation / rotation p95 at 30 Hz (m / °) | 0.50290 / 0.24098 | 0.50287 / 0.16607 |

Laser returned valid ranges at every sampled shot in this campaign. Native AHRS matched actual A to within 1.12 × 10⁻¹⁵ rad. E1 ideal gyro was zero and specific-force magnitude was 9.81 m/s². The disturbed forces include both gravity projection and actual I translation, including the mounting lever. The JSON records force and rate distributions, component reference errors, A/C relative pose increments and bias statistics. Visual examples at the same 11.232 s camera acquisition show the actual scenes from both mounts. [Optical fixture image](optical-fixture.png) · [Rigid image](rigid-image.png) · [Stabilized image](stabilized-image.png)

Both nominal flights sampled initial gyro bias `[-0.00323745, 0.00156039, 0.00567513]` rad/s and accel bias `[-0.05042876, 0.19387353, -0.07198374]` m/s². Their final biases were `[-0.00286048, 0.00159651, 0.00541402]` rad/s and `[-0.05069641, 0.19256641, -0.07134279]` m/s². Measured per-axis white RMS was 0.002793/0.002797/0.002778 rad/s and 0.022225/0.022709/0.022421 m/s². Initial bias, walk, white draws and effective schedule match exactly between E2 and E3, and ideal+bias+white closes within 1.84 × 10⁻¹⁵ in the recorded SI vectors. The short inertial-only omitted/explicit pair produced 1,749 identical nominal records. Its ideal source and AHRS were identical to the corresponding camera-enabled ideal flight. GPU-to-GPU PNG identity was not tested.

## Reproduce

From the repository root, with a Webots display:

```bash
export PYTHONPATH="$PWD/src/webot_package:${PYTHONPATH:-}" PYTHONDONTWRITEBYTECODE=1
out=$(mktemp -d)
python3 tools/analysis/probe_payload_sensors.py "$out/probe" >"$out/probe.console" 2>&1
bash docs/vslam-fw-a5a/reproduce.sh "$out"
bash docs/vslam-fw-a5a/repeat-imu.sh "$out"
python3 tools/analysis/validate_payload_sensors.py "$out" "$out/evidence" --a4c /tmp/fw-a4c
```

The A4c directory supplies its archived `e3.jsonl` and `e4.jsonl` reference records. The unified and dedicated launchers accept named or custom acquisition and IMU profiles. Raw acquisition without an override always selects nominal or errors during preflight. The current manifest additionally labels the resolved camera and laser implementation identities, added during final dry-run verification. [User workflow](../guides/unified-mission-execution.md#fixed-wing-native-payload-sensor-recording)

## Regression, scope and handoff

115 selected tests passed. The suites were `test_slam_sensors.py` (7 new instances), `test_slam_payload.py`, `test_slam_payload_webots.py`, `test_fixed_wing_model.py`, `test_fixed_wing_guidance.py`, `test_fixed_wing_webots_mission.py`, `test_fixed_wing_wind.py`, `test_fixed_wing_disturbance.py`, `test_mission_results.py`, `test_mission_motion.py` and `test_mission_runner.py`. The tests cover deterministic initialization and replay, ideal identity, separate defaults and seed, invalid acquisition and duplicate rejection, axis and lag correlation, 8/32 ms stochastic scaling, centered force and rate, camera configuration and scheduling.

Added `imu_errors.py`, `slam_sensor_config.py`, `slam_sensors_webots.py` and seven named profiles under `src/webot_package/webot_package/payload_resources/{imu,sensors}`. Updated `fixed_wing_webots.py`, `slam_payload_webots.py`, `mission_runner.py`, `mission_results.py` and packaging in `src/webot_package/setup.py`. Added `src/webot_package/test/test_slam_sensors.py`, `tools/analysis/probe_payload_sensors.py` and `tools/analysis/validate_payload_sensors.py`. Added this report, acceptance, examples, scripts, three acquired PNGs, plot and summary under `docs/vslam-fw-a5a/`. Updated the independent payload ADR, payload contract and unified execution guide, and added the native measurement contract.

The validated IMU represents synthetic kinematic force and angular velocity with MEMS-inspired errors. It has no calibrated aircraft vibration, axis misalignment, clipping, temperature effects or actual AHRS filter. FW-A5b should publish native Camera and CameraInfo, dedicated orientation, corrupted raw IMU and laser in ROS. Use acquisition/reference stamps, keep diagnostic truth and bias separate, validate synchronization and reference frames, and preserve the established LocalSLAM attitude-only route. FW-A5a establishes sensor evidence for that work.
