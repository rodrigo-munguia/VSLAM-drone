# FW-A5b · Common cross-platform ROS payload

**Outcome A for the common ROS dataset and unaided LocalSLAM interface. GO for a bounded FW-A6 using the existing delayed feature initialization and historical attitude input.** Both aircraft completed rigid and approximate-stabilized flights with live ROS publication and MCAP recording. Bag validation found no missing native acquisitions or timestamp discrepancies. Separate DDS subscribers verified replay. A disabled LocalSLAM component accepted the camera calibration on its existing subscription. Navigation-aided initialization and long-range landmark depth initialization remain outside this gate.

[Machine-readable validation](validation.json) · [ROS topic contract](../contracts/slam-payload-ros-v1.md) · [Native FW-A5a evidence](../vslam-fw-a5a/REPORT.md) · [Native FW-A5c evidence](../vslam-fw-a5c/REPORT.md)

## Existing interfaces and compatibility

The source of the legacy path is the Mavic ROS driver and `WEBOTb` in `src/webotbridge/src/webotbridge_component.cpp`. Its depth-10 subscriptions consume `camera`, `imu`, `ds0`, `ds_tfa300l`, and `webot_robot/gps`. Aircraft GPS is also the source of legacy ground-truth, normalized external XY and the derived altitude output. The node publishes legacy custom messages and parallel standard outputs. The independent payload runs through the native executors, which leave these legacy publishers outside the new graph.

| Interface | Existing standard producer and LocalSLAM consumer | Independent payload policy |
|---|---|---|
| Visual image | `WEBOTb/image` feeds private `~/image`, Image, reliable volatile depth 10 | Remap to `/payload/image`, native RGB8, optical frame and acquisition stamp. Existing callback converts to MONO8. |
| Calibration | `WEBOTb/camera_info` feeds private `~/camera_info`, CameraInfo, configurable reliability and volatile depth 5 | Use camera-info mode and remap. Do not use legacy intrinsics. |
| Attitude | `WEBOTb/imu_out` feeds private `~/imu`, Imu, depth 10 | Remap native dedicated AHRS. The existing conversion uses roll, negative pitch and negative yaw internally. |
| Sonar and laser | `downward_range` and `laser_range` are distinct bridge outputs. LocalSLAM only consumes `~/downward_range` in standard mode. | Record the independent beam as Range. The legacy landmark association assumes a 0.4–6 m downward depth hint. Leave this input disconnected for the primary FW-A6 profile and use the existing delayed initializer. |
| Altitude | `WEBOTb/altitude` feeds `~/altitude`, mavros_msgs/Altitude. Pressure is an exclusive alternative. | Disable the update with `Altitude_update:=false`. The update otherwise latches its first reference, applies `Alt_h_2_d`, and uses relative depth. |
| Velocity and external XY | `~/body_velocity` accepts TwistWithCovarianceStamped. `~/external_position_xy` accepts PointStamped and converts XY by diag(1,−1). | No aircraft-origin substitute. Disable `Speed_update` for the unaided profile. |
| Truth | Bridge GPS `GT_topic` and `ground_truth/path` describe the legacy reference. | Evaluate against actual committed AHRS pose transformed into the estimator's local frame. Keep aircraft pose separately. |
| Clock and control | Legacy Webots execution owns its clock. LocalSLAM exposes `~/enable`, `~/reset`, `~/handover` and the legacy run service. | One clock from the native trace. Use simulation time on consumers. Experiment markers do not call lifecycle services. |

Sources include `localslam_component.cpp` subscription setup, `sensor_conversions.cpp`, `sensors_callbacks.cpp`, `range_frame_association.hpp`, `sensor_input_plan.hpp`, and `ekf_altitude_update.cpp` in `src/localslam/src`.

## Common adapter and calibration

The unified launcher starts a worker after native preflight. A read-only tail follows committed JSONL and pulls native PNGs at their recorded acquisition. The same message conversion runs for embedded fixed-wing rows and the multirotor payload sidecar. Only the path to the native stream differs. The worker uses its own ROS context, one publisher per topic, bounded DDS KeepLast queues, and an optional synchronous MCAP writer on the same worker. Webots owns the step loop. There is no ROS acknowledgement in the simulator path. The worker drains the trace at launcher exit, flushes the bag and shuts down its context. A startup publisher conflict or bridge failure is reported in the run outcome. Disk-backed tailing can introduce wall-time backlog during fast execution.

The default calibration is packaged in `payload_resources/calibration/webots-pinhole-default.json` and the launcher records its digest. The production Camera uses Webots rectilinear perspective, no noise or Lens node, 400 × 240 pixels and horizontal FOV 1.57 rad. Square pixels give `fx=fy=200.159329` px, `cx=199.5` and `cy=119.5` at pixel centers. CameraInfo uses zero D, identity R, zero translation in P, default binning and full-frame ROI. Each native image and its CameraInfo share the optical frame and exact stamp. Custom sensor geometry resolves through the same formula. [Webots Camera reference](https://cyberbotics.com/doc/reference/camera)

The fresh fixture rendered five identifiable targets at depths 5–9 m, near the center and four corners, at three camera attitudes. An independently known world point and the actual optical pose predicted its pixel center. Before evaluating, the limit was set to 2 px to cover finite markers and rasterized centroids. All 15 observations passed at **0.171 px RMS and 0.363 px maximum** radial error. The [first fixture image](projection.png) and per-axis errors in [validation.json](validation.json) show the actual sampling. The separate A5a rotating-ground fixture also gave 0.327 px RMS, 0.490 px max, native AHRS quaternion discrepancy below 1.2 × 10⁻¹⁶ and slant-range discrepancy below 4 × 10⁻¹⁵ m against the known plane.

The camera optical convention is right/down/forward, body and payload are FLU, and truth is ENU. The default `T_A_C` has translation [0.10, 0, 0] m and active XYZW [√0.5, −√0.5, 0, 0]. Inverse rotation composed with LocalSLAM's FLU-to-internal diag(1,−1,−1) gives its robot-to-optical rotation parameterization at `Mono_cam_2_robot_axis_z=π/2`, with other angles zero. The corresponding positional parameters are [0.10, 0, 0] m. These are the default assembly values. An altered assembly needs matching explicit extrinsics. Static TF exposes only payload-internal sensor transforms. The evaluation origin is A, coincident with P and I under the default assembly. Published truth is pose-only, so payload velocity and relative-mount lever motion require measured-pose differentiation if later needed.

## Timing and transport

For each tick the adapter releases clock, committed truth and available measurements. CameraInfo is submitted before its paired image. DDS ordering across topics is independent. The raw IMU describes tick k and appears in that tick's truth history, with the bag record at k+1. The first and final derivative endpoint omissions are intentional. Nominal covariance uses white-density squared over sample period, independently of the bias process. Sensor field conversions, invalid laser sentinels, QoS, frame names and replay clock ownership are specified in the [ROS contract](../contracts/slam-payload-ros-v1.md). Native raw diagnostic truth remains with its original timestamps and independent seed in each run's JSONL.

## Runtime campaign

| Run | Aircraft and mount | Terminal | Camera and CameraInfo each | AHRS | Raw IMU | Laser | Bridge elapsed |
|---|---|---:|---:|---:|---:|---:|---:|
| E1 | Fixed wing, rigid, ideal | 14.000 s | 437 | 1,750 | 1,749 | 350 | 14.67 s |
| E2 | Fixed wing, approximate, nominal MEMS | 14.000 s | 437 | 1,750 | 1,749 | 350 | 14.28 s |
| E3 | Physical multirotor, rigid, ideal | 104.256 s | 3,258 | 13,032 | 13,031 | 2,606 | 91.11 s |
| E4 | Physical multirotor, approximate, nominal MEMS | 104.256 s | 3,258 | 13,032 | 13,031 | 2,606 | 95.84 s |

The fixed-wing pair used North Authority and the multirotor pair used the 5 m/s stop, hover and resume mission. Estimators stayed disabled. Rates were 31.25 Hz camera, 125 Hz AHRS and raw IMU, and 25 Hz laser. Each multirotor run preserved the 77 invalid below-minimum readings as −∞, with 2,529 valid laser samples. The fixed-wing laser was valid throughout. Clock and each pose stream contained 1,751 samples per fixed-wing run and 13,033 per multirotor run. There were zero missing acquisitions, duplicate stamps, or measurement-to-pose timestamp residuals. The native-to-MCAP check reproduced every message field, including pixels, inertial channels, clock, TF and ground truth. It allowed serializer padding and ROS float32 representation. DDS subscribers replayed all four bags and matched every per-topic count and semantic message digest. Middleware subscriber delivery was counted during replay. A separate subscriber did not count deliveries during active flight. Wall-clock per-message transport latency was not instrumented. The bridge elapsed time includes startup and final drain and establishes end-to-end throughput for these specific runs.

Aircraft-only telemetry exactly matched the equivalent A5a native fixed-wing run for both E1/E2. E3 and E4 respectively matched their corresponding A5c native multirotor experiments exactly. Across the matched multirotor mount modes, the largest logged numeric component difference was 1.76 × 10⁻⁷, below the A5c threshold of 10⁻⁶. Native pose verification and sample-to-pose association were retained. All combinations used the same ROS topic and frame semantics. Fixed wing used its existing known next pose. Multirotor retained the causal previous-body hold. Each supported the same common capture and replay pipeline.

## FW-A6 boundary

The disabled-component test loaded `localslam::EKFslam` from the installed workspace, remapped the three standard inputs, and observed `CameraInfo applied (raw): 400x240` with the packaged focal lengths and principal point. No enable call was sent. This verifies subscription and calibration compatibility, without evaluating estimator behavior.

For initial FW-A6 experiments, use the existing `historical_attitude` initialization and delayed feature initializer. Keep the existing `legacy_instant` path available for controlled comparisons. Historical attitude uses pre-enable samples, default 1 s history, 10 samples minimum and 0.1 s maximum age. Fixed wing can provide history while moving. Multirotor startup includes settling and contact transients, so declare the intended operational enable window separately from recording. `--estimator-enable-time` and `--evaluation-start` mark this policy. A 10 s preparation interval is a candidate experiment schedule. Actual readiness must come from the estimator.

The navigation-aided mode additionally needs acquisition-stamped `~/external_position_xy` at the estimator reference point before enable. It estimates a local origin at t0, applies the existing XY cutoff, and reports aiding completion through its lifecycle state. No synthetic XY source is provided here. The recommended GO does not cover navigation-aided initialization, auxiliary-altitude fusion, use of the long-range beam for landmark depths, or raw IMU fusion. None is essential to the proposed first unaided experiment.

## Reproduction and files

The four bags and associated manifests, PNGs and native telemetry are in `/tmp/fw-a5b-live`. The projection work is in `/tmp/fw-a5b-projection-final`. Use a working Webots display, ROS Jazzy and the built workspace. Keep bags out of the repository.

```bash
out=$(mktemp -d)
bash docs/vslam-fw-a5b/reproduce.sh "$out"
for tag in e1 e2 e3 e4; do bash docs/vslam-fw-a5b/replay.sh "$out" "$tag"; done
bash docs/vslam-fw-a5b/interface-smoke.sh "$out"

source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/src/webot_package:${PYTHONPATH:-}"
python3 tools/analysis/probe_payload_projection.py "$out/projection"
python3 tools/analysis/probe_payload_sensors.py "$out/device-fixture"
python3 tools/analysis/validate_payload_ros.py "$out" "$out/validation.json" \
  --fixture "$out/device-fixture/fixture.jsonl" --projection "$out/projection/projection.json"
```

All 151 selected automated test instances passed. This repeated the 142-test A5c regression selection and added nine FW-A5b cases covering conversion, calibration, immutable transform ownership, raw IMU timing and covariance, laser validity, trace draining and both launchers’ opt-in preflight.

The implementation adds `webot_package/payload_ros.py` and the calibration resource under `src/webot_package/webot_package`. It updates the unified `mission_runner.py`, `src/webot_package/{package.xml,setup.py}`, adds `test_payload_ros.py` and extends `test_mission_runner.py`. Analysis utilities are `tools/analysis/{probe_payload_projection,validate_payload_ros}.py`. This directory holds the report, reproducible scripts, validation summary, and fixture image. Documentation updates cover the payload ADR, both native contracts, the new ROS contract, the execution guide and the follow-on link in FW-A5c.
