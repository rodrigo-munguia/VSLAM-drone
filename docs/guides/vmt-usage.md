# Visual Marker Tracking (VMT): operator guide

VMT (`src/vmt/`) detects ArUco markers in calibrated camera images, estimates each
marker's position and orientation in the map frame, and keeps one persistent track per
marker ID. Tracks survive while the marker is out of view and are updated when it is
seen again.

VMT does not estimate the vehicle pose. It needs vehicle position and attitude from an
external source. It does not depend on LocalSLAM, GlobalSLAM, NAM or UAV Accelerator.

- Technical design: [VMT-DESIGN-001](../design/visual-marker-tracking.md)
- Accepted results: [VMT-M1 summary](../milestones/vmt-m1.md)

## Build

Requires ROS 2 Jazzy and OpenCV with the contrib `aruco` module (tested with 4.6.0, the
Ubuntu 24.04 version). Other dependencies are in `src/vmt/package.xml`. The benchmark also needs
Webots R2025a and `ros-jazzy-rviz2`.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select interfaces vmt webot_package
source install/setup.bash
```

`webot_package` needs `interfaces`; `vmt` alone does not. Keep using the same
`--symlink-install` choice as the existing build tree; mixing them can fail.

Tests: `colcon test --packages-select vmt && colcon test-result --test-result-base build/vmt`

## ROS interfaces

Topic names below are the defaults; each has a parameter.

| Input | Type | Notes |
|---|---|---|
| `/payload/image` | `sensor_msgs/Image` | Stamp is the acquisition time |
| `/payload/camera_info` | `sensor_msgs/CameraInfo` | Must match the image size |
| `/payload/imu` | `sensor_msgs/Imu` | **Orientation only**, from an AHRS |
| `/payload/external_position_xy` | `geometry_msgs/PointStamped` | `split_xy_z` mode |
| `/payload/navigation_altitude` | `geometry_msgs/PointStamped` | `split_xy_z` mode, uses `z` |
| `/payload/external_position_xyz` | `geometry_msgs/PointStamped` | `complete_xyz` mode |
| `/tf_static` | TF | Camera optical frame to body |

- **Attitude is not raw IMU data.** Only the orientation is used; rates and accelerations
  are ignored. A message with `orientation_covariance[0] = -1` (no orientation, as on
  `/payload/imu_raw`) is rejected.
- **Position mode:** `position_input_mode` is `split_xy_z` (default) or `complete_xyz`.
  In split mode the two messages must have equal stamps.
- **Extrinsics:** `extrinsics_source` is `tf_static` (default) or `configured`, which uses
  the `extrinsics_*` values.
- **Frames:** map `odom` (ENU), body `payload_ahrs` (forward-left-up), camera
  `payload_camera_optical`. Messages with other frame IDs are rejected.
- **Timing:** all stamps must share one clock. Each image is processed with the pose
  interpolated at its stamp, so navigation samples are needed at that time or on both
  sides of it. An image waits up to 200 ms of sensor time, then is dropped as a timeout.
  VMT never uses the latest pose instead. Input QoS is reliable.

| Output | Type | Notes |
|---|---|---|
| `/vmt/detections` | `vision_msgs/Detection3DArray` | All maintained tracks |
| `/vmt/image_tracks` | `sensor_msgs/Image` | Annotated image |
| `/vmt/markers` | `visualization_msgs/MarkerArray` | RViz poses and covariance |
| `/vmt/frame_diagnostics` | `std_msgs/String` (JSON) | On in the benchmark, off by default |
| `/vmt/track_markers` | action `vmt/action/TrackMarkers` | Start and stop processing |

In `/vmt/detections`, `id` is `aruco_4x4_50/<marker ID>` and `class_id` is `aruco_4x4_50`.
Each detection's own stamp is its **last accepted observation**. The array stamp is the
image or publication time. The score is a placeholder, not a calibrated confidence.

## Main parameters

| Parameter | Default | Benchmark | Meaning |
|---|---|---|---|
| `aruco_dictionary_id` | 0 | 0 | OpenCV dictionary; 0 is `DICT_4X4_50` |
| `marker_side_length_m` | 1.0 | 1.5 | Black square side. A wrong value scales range |
| `aruco_corner_refine` | `adaptive_subpix` | same | Or `subpix` (fixed 5 px), `none` |
| `aruco_adaptive_window_beta` / `_min` / `_max` | 0.40 / 2 / 5 | same | Refinement half-window, px |
| `additional_position_noise_xy_m` | 0.0 | 0.0 | Extra horizontal uncertainty, per axis |
| `additional_position_noise_z_m` | 0.0 | 0.0 | Extra vertical uncertainty |
| `auto_start` | true | true | Process from startup, or wait for a goal |
| `idle_detection_publish_rate_hz` | 2.0 | 2.0 | Publication rate while stopped |
| `tentative_expiration_enabled` | false | true | Remove unsupported Tentative tracks |
| `tentative_max_unsupported_age_s` | 5.0 | 5.0 | Age limit when enabled |
| `detections_include_tentative` | false | true | Also publish unconfirmed tracks |

**Additional position uncertainty** is a standard deviation in metres added to each
marker measurement. Leave it at zero for accurate navigation. Otherwise set it to the
expected navigation position error. It is a constant, not navigation covariance
propagation: it does not cover bias, drift or attitude error.

Files in `src/vmt/config/`: `vmt_dev_params.yaml` (generic), `vmt_benchmark_params.yaml`
(benchmark), and two overlays loaded after one of those: `vmt_noisy_nav_overlay.yaml`
(horizontal 0.50 m) and `vmt_action_control_overlay.yaml` (`auto_start: false`).

To run VMT alone against a running sensor source:

```bash
ros2 launch vmt vmt.launch.py params_file:=/path/to/params.yaml use_sim_time:=false
```

## Twelve-marker oval benchmark

Three laps, with Webots rendering, the Tracking Shot view and RViz. A flight takes about
five minutes. Run from the repository root; Ctrl-C stops everything.

```bash
# 1. Ideal navigation
./launch/stacks/webots_vmt_benchmark.sh

# 2. 0.50 m horizontal navigation noise, with compensation
./launch/stacks/webots_vmt_benchmark.sh \
  --sensors slam-sensors-vmt-nav-xy50 \
  --vmt-overlay src/vmt/config/vmt_noisy_nav_overlay.yaml

# 3. Start stopped, controlled by the action
./launch/stacks/webots_vmt_benchmark.sh \
  --vmt-overlay src/vmt/config/vmt_action_control_overlay.yaml
```

- In command 2 the launcher still prints `nav=ideal`; `--sensors` overrides it.
- `--nav noisy` selects a different profile that also has 0.05 m altitude noise. It does
  not enable compensation, and it has not been validated with the overlay.
- `--vmt-overlay` takes one file. To combine overlays, write one with both settings.
- Logs go to `artifacts/runtime/vmt-benchmark-<time>/`. Other options: `--help`.
- `--smoke` is a short sensor check, not a tracking validation.

### Controlling and monitoring

The benchmark runs in its own ROS domain, so set this in every other terminal:

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
export ROS_DOMAIN_ID=73 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

```bash
ros2 run vmt track_markers_client start   # start or restart; stays open, Ctrl-C stops VMT
ros2 run vmt track_markers_client stop    # stop from another terminal
ros2 topic hz /vmt/detections             # image rate running, 2 Hz stopped
ros2 topic echo /vmt/detections --once
```

`ros2 action` needs the `ros-jazzy-ros2action` package:

```bash
ros2 action info /vmt/track_markers -t
ros2 action send_goal /vmt/track_markers vmt/action/TrackMarkers "{}"
```

`vmt_node.log` reports the state, image counts and drops every 5 s. In
`drop(dup/ovf/to/nav)`, `to` counts navigation timeouts.

### RViz

RViz opens by default with `src/vmt/config/vmt_benchmark.rviz`. It shows ground-truth
markers (green), estimates (yellow Tentative, orange Confirmed), 2σ uncertainty, the
vehicle and its paths, and short-lived halos and lines for markers being observed.

## Start and stop behaviour

- A goal starts processing and stays active until canceled. It never completes by itself.
  A second goal is rejected.
- If VMT is already running, a goal takes control without interrupting it. Canceling that
  goal stops processing, even with `auto_start: true`.
- Canceling keeps every track. The result is `CANCELED` with `success: true`.
- While stopped, `/vmt/detections` keeps publishing the stored estimates. Observation
  stamps do not change, so use them to judge age.
- After a restart only images acquired after it are used.
- Tentative expiration is evaluated on the first image after a restart, and the stopped
  time counts. Confirmed tracks do not expire.
- A backward jump of the simulation clock clears all tracks and aborts an active goal
  (`success: false`), leaving VMT stopped. Without a goal, VMT stays in its current state.

## Known limitations

- Validated only in simulation, on one trajectory, with static markers.
- Confirmed means consistent evidence, not a guaranteed accuracy. With noisy navigation,
  some markers were 0.17–0.38 m off when first Confirmed.
- Reported covariance is not calibrated and is generally too small.
- A Confirmed track cannot recover from a wrong pose, and a false decode that persists
  could be Confirmed.
- Navigation bias, drift and attitude error pass directly into marker estimates.
- If the node stalls for a few hundred milliseconds, queued images can time out.
