# VSLAM external rosbag dataset contract

**Version:** `vslam-dataset-contract/1.0.0`  
**Date:** 2026-12-04  
**Scope:** Standalone replay into production LocalSLAM (`Sensor_input_mode: standard`) and optional GlobalSLAM  
**Normative ADR:** [`docs/adr/standalone-rosbag-replay.md`](../adr/standalone-rosbag-replay.md)

This document is the **external** specification for datasets recorded independently of Webots or the integrated UAV bringup. Implementations of acquisition tools **should** target this contract; the replay preflight validator **shall** enforce fatal rules marked **FATAL**.

---

## 1. Storage and transport

| Item | Requirement |
|------|-------------|
| Format | ROS 2 bag (rosbag2): `sqlite3` or `mcap` |
| Playback | Standard `ros2 bag play` with operator-selected `--topics` and optional `--rate`, `--clock` |
| QoS | Record with QoS compatible with replay (reliable for calibration and images recommended) |
| TF | **Not required** for minimum profiles unless future slices add explicit TF validation |

---

## 2. Estimator interface summary (production)

Subscriptions opened in **`standard`** mode (`sensor_input_plan.hpp`):

| Internal remap (private) | Default public topic | Message type |
|--------------------------|----------------------|--------------|
| `~/image` | `/EKFslam/image` | `sensor_msgs/msg/Image` |
| `~/camera_info` | `/EKFslam/camera_info` | `sensor_msgs/msg/CameraInfo` (if `Calibration_source: camera_info`) |
| `~/imu` | `/EKFslam/imu` | `sensor_msgs/msg/Imu` |
| `~/body_velocity` | `/EKFslam/body_velocity` | `geometry_msgs/msg/TwistWithCovarianceStamped` |
| `~/downward_range` | `/EKFslam/downward_range` | `sensor_msgs/msg/Range` |
| `~/altitude` **or** `~/pressure` | `/EKFslam/altitude` or `/EKFslam/pressure` | `mavros_msgs/msg/Altitude` **xor** `sensor_msgs/msg/FluidPressure` |

Always retained (not part of minimum viable profiles unless YAML enables updates):

| Topic arg | Message | Use |
|-----------|---------|-----|
| `Rangetobase_topic` | custom / legacy | `Ground_station_range_update` → `Rangetobase_update` |
| `Robotstate_topic` | legacy | GPS / robot state legacy paths |

**Measurement time:** `header.stamp` on each message (converted in `sensor_conversions.cpp`).  
**Invalid stamp:** `sec` and `nanosec` must form a valid time; preflight scans samples for zero/invalid patterns where they block init.

---

## 3. Modality specifications

### 3.1 Monocular camera (required for visual LocalSLAM)

| Field | Specification |
|-------|----------------|
| Status | **Required** when `Visual_update: true` (all shipped quad profiles) |
| Type | `sensor_msgs/msg/Image` |
| Encoding | `mono8` or `8UC1` (others may be converted if cv_bridge succeeds — **WARN** if unusual) |
| Resolution | Must match calibration (`width`×`height`) |
| `header.stamp` | **Acquisition time** in the playback clock domain |
| `header.frame_id` | Optical frame; should match CameraInfo when used |
| Physical meaning | Downward (or mounted) grayscale scene for feature tracking |
| Estimator deps | `Mono_cam_img_rows/cols`, intrinsics, distortions, extrinsics `Mono_cam_2_robot_*` |

### 3.2 Camera calibration

| Field | Specification |
|-------|----------------|
| Status | **Required** if `Calibration_source: camera_info`; **optional** if `Calibration_source: yaml` (intrinsics from estimator YAML) |
| Type | `sensor_msgs/msg/CameraInfo` |
| Models supported | `plumb_bob`, `plumb_bob_k3`, or empty — **FATAL** if `equidistant`, `rational_polynomial`, etc. (`camera_calibration.hpp`) |
| Coefficients used | **k1, k2 only** (Bouguet radial). **FATAL/WARN:** \|p1\|, \|p2\|, \|k3\| above epsilon when claimed unsupported |
| `Camera_info_image_path` | `raw`: use `K` + `D`. `rectified`: use `P`, force D=0 — **FATAL** if non-zero D in rectified mode |
| binning | `binning_x/y` ∈ {0,1} only |
| ROI | Full frame only |
| Pairing | Must be the **same logical camera** as the selected image topic |

### 3.3 Attitude (IMU orientation)

| Field | Specification |
|-------|----------------|
| Status | **Required** |
| Type | `sensor_msgs/msg/Imu` |
| Fields | `orientation` quaternion required (finite, normalized); `angular_velocity` not required for attitude update |
| Convention | ROS REP-103 body frame; converted to internal roll/pitch/yaw via `ros_rpy_to_internal` |
| Units | radians (implicit in RPY extraction) |
| Timestamp | `header.stamp` acquisition time |
| Validity | Rejected if orientation unavailable or non-finite (`imu_to_internal_att`) |
| Estimator deps | `Sigma_att_update`, `Attitude_meas_min_interval_ms` (selection), init uses earliest attitude |

### 3.4 Altitude — derived (default)

| Field | Specification |
|-------|----------------|
| Status | **Required** when `Altitude_input_mode: derived_altitude` (default quad YAML) |
| Type | `mavros_msgs/msg/Altitude` |
| Field used | **`relative`** (finite double) — barometric/ fused relative altitude semantics as in mavros |
| Units | meters (consistent with mavros convention) |
| Timestamp | `header.stamp` |
| Exclusive | Must **not** also supply `FluidPressure` on the pressure subscription |

### 3.5 Altitude — fluid pressure (alternate)

| Field | Specification |
|-------|----------------|
| Status | **Required** when `Altitude_input_mode: fluid_pressure` |
| Type | `sensor_msgs/msg/FluidPressure` on `~/pressure` |
| Reference | `Pressure_reference_policy` (e.g. `first_valid`), `Pressure_t0_K`, min/max Pa gates |
| Timestamp | `header.stamp` |
| Exclusive | Must **not** play `mavros_msgs/Altitude` simultaneously |

### 3.6 Downward range

Production subscribes to downward range in `standard` mode. Range samples gate **visual depth association** (`Range_assoc_min_m` / `Range_assoc_max_m`). When `Range_allow_altitude_fallback` is true (default), altitude may supply depth if range is stale — **this does not remove the subscription** and is not a substitute for a missing range topic in replay configuration.

| Field | Specification |
|-------|----------------|
| Status | **Required** for contract profiles A/B/C (mapped bag topic must exist and validate) |
| Type | `sensor_msgs/msg/Range` |
| Field | `range` finite; gated by `min_range`/`max_range` when consistent |
| Units | meters (`sensor_msgs/Range` convention) |
| Frame | `header.frame_id` should reflect downward sensor; association to image uses existing pending-slot semantics |
| Estimator deps | Range gates in conversion; YAML noise sigmas |

### 3.7 Body velocity (optional aiding)

| Field | Specification |
|-------|----------------|
| Status | **Required** iff `Speed_update: true` |
| Type | `geometry_msgs/msg/TwistWithCovarianceStamped` |
| Fields | `twist.twist.linear` x,y,z finite → internal body speeds |
| Status if false | Must not be required; absence is **OK** when `Speed_update: false` and `Visual_update_min_vel_for_update_feats < 0` |

### 3.8 Range-to-base (optional)

| Field | Specification |
|-------|----------------|
| Status | **Optional**; required only if `Ground_station_range_update: true` |
| Topic | `Rangetobase_topic` (default `/Rangetobase_topic`) |
| Note | Production quad YAML typically **false**; Webots used a separate noisy publisher |

### 3.9 Ground truth (evaluation only)

| Field | Specification |
|-------|----------------|
| Status | **Optional**; never required for estimator operation |
| Typical topics | `/ground_truth/path` (`nav_msgs/Path`), `/GT_topic` (`geometry_msgs/PointStamped`) for Plot2 |
| Rule | Must **not** be remapped into estimator inputs or GlobalSLAM |

### 3.10 GlobalSLAM-specific (not bag inputs)

| Item | Source |
|------|--------|
| Keyframes | Published by LocalSLAM on `Kf_topic` (default unnamespaced publisher name in component) |
| EstimatorReference | `/EKFslam/estimator_reference` from LocalSLAM |
| Raw sensors into GS | **Not required** |

---

## 4. Minimum dataset profiles

### Profile A — `localslam_no_velocity`

| Stream | Required |
|--------|----------|
| Monocular image | yes |
| IMU attitude | yes |
| Downward range | yes |
| Altitude (`derived_altitude` **or** `fluid_pressure` per YAML) | yes |
| CameraInfo | per `Calibration_source` |
| Body velocity | no |
| Range-to-base | only if `Ground_station_range_update: true` |
| Ground truth | no |

**Estimator YAML alignment:** `Speed_update: false`, `Visual_update: true`, `Sensor_input_mode: standard`.

### Profile B — `localslam_with_velocity`

Profile A plus:

| Stream | Required |
|--------|----------|
| Body velocity | yes |

**Estimator YAML alignment:** `Speed_update: true`.

### Profile C — `localslam_globalslam`

Profile A or B plus:

| Requirement | Detail |
|-------------|--------|
| LocalSLAM | Profile A or B |
| Calibration | **`Calibration_source: yaml`** recommended; `Mono_cam_*` must match `globalslam_params.yaml` |
| GlobalSLAM params | Same resolution, fc, cc, alpha_c, distortions as LocalSLAM |
| Processing | Operator enables `/gslam/enable` after KF + EstimatorReference flow |
| Feedback | `Slam_feedback` / corrections off unless explicitly validated |

Ground truth remains optional.

---

## 5. Topic selection YAML (normative shape)

Operator supplies a **topic map** separate from estimator tuning. Example: [`tools/rosbag_replay/config/example_topics.yaml`](../../tools/rosbag_replay/config/example_topics.yaml).

Rules:

1. Each **logical stream** (e.g. `monocular_camera`) maps **one** bag topic → **one** launch remap target.
2. **Calibration pairing:** `cameras.<name>.image_stream` and `calibration_stream` must reference the same camera block.
3. **Exclusive altitude:** config must not mark both `altitude_relative` and `fluid_pressure` as required.
4. **`playback_allowlist`:** only listed streams may be passed to `ros2 bag play --topics`.
5. **Ambiguity FATAL:** duplicate bag topics selected for two streams; required stream missing from bag; message type mismatch vs contract.
6. **Incompatibility FATAL:** profile requires velocity but stream disabled; `camera_info` required but bag lacks topic.

Reporting format (preflight):

```
[FATAL] topics.monocular_camera: bag topic '/foo' not found in metadata
[WARN]  topics.imu_attitude: median rate 220 Hz >> typical; check Attitude_meas_min_interval_ms
[INFO]  bag contains 14 extra topics (not played)
```

---

## 6. Calibration contract

### 6.1 Estimator camera model (LocalSLAM)

Documented in `src/localslam/src/camera_calibration.hpp`:

- Intrinsics: `fc_u`, `fc_v`, `cc_u`, `cc_v`, `alpha_c`
- Distortion: **k1, k2 only** on **raw** images (internal undistort in projection)
- Extrinsics: `Mono_cam_2_robot_axis_{x,y,z}`, `Mono_cam_2_robot_pos_{x,y,z}` (YAML)
- Range sensor extrinsics: embodied in mounting convention + YAML (no separate Range CameraInfo)

### 6.2 GlobalSLAM

- Uses **`Mono_cam_*` from globalslam YAML** — must match LocalSLAM when using yaml calibration.
- **Does not** subscribe to CameraInfo.

### 6.3 Calibration manifest (required for replay)

Replay with `calibration_source: camera_info` **requires** a dataset-associated manifest with verified `Mono_cam_2_robot_*` (FATAL if missing). Preflight rejects silently inheriting Webots defaults.

```yaml
contract_version: vslam-calibration-manifest/1.0.0
streams:
  image_topic: /slam/camera2/image
  camera_info_topic: /slam/camera2/camera_info
conventions:
  body_frame: base_link
  camera_frame: camera_optical
provenance: "…"
extrinsics:
  Mono_cam_2_robot_axis_x: …
```

Legacy example (intrinsics record only):

```yaml
contract_version: vslam-dataset-contract/1.0.0
camera:
  width: 400
  height: 240
  fc_u: 200.0
  fc_v: 200.0
  cc_u: 200.0
  cc_v: 120.0
  alpha_c: 0.0
  distortions: [0, 0, 0, 0, 0]  # k1,k2 in first two slots
  image_path: raw  # or rectified
extrinsics:
  Mono_cam_2_robot_axis_x: 0.0
  Mono_cam_2_robot_axis_y: 0.0
  Mono_cam_2_robot_axis_z: 1.5707963268
  Mono_cam_2_robot_pos_x: 0.1
  Mono_cam_2_robot_pos_y: 0.0
  Mono_cam_2_robot_pos_z: 0.0
pressure:
  reference_policy: first_valid
  t0_K: 288.15
```

Preflight **validates** manifest against estimator YAML when paths are provided; **does not** silently drop unsupported distortion terms.

### 6.4 Populating estimator YAML

Validated manifest values should be copied into the referenced **`quad_params*.yaml`** (or launch overrides for `Calibration_source` / `camera_info_image_path` only). No new calibration parser in the estimator is required.

---

## 7. Sensor frequency policy

**Measure** from message `header.stamp` deltas over a streaming sample (not playback wall time).

| Parameter | Relationship |
|-----------|----------------|
| `Mono_cam_frame_period` | Should be ≈ `1 / median_camera_fps` (validate ± tolerance — **WARN**) |
| Camera FPS | Drives visual measurement rate; irregular gaps **WARN** |
| `Attitude_meas_min_interval_ms` | Intentional decimation vs acquired IMU rate — **INFO** if acquired rate vastly higher |
| `Max_freq_output` | Caps publish cadence, not sensor rate |
| Visual tracking | Assumes grayscale frames at roughly configured period; large mismatch **WARN** |

Policy:

- **Derive / report:** observed median and p95 intervals per modality.
- **Validate:** against manifest or YAML expectations.
- **Do not auto-overwrite** estimator tuning in the tool without operator flag and documented justification.

Distinguish:

- **Acquisition frequency** (stamp deltas in bag)
- **Correction frequency** (estimator diagnostics / `time_diag` after run)

---

## 8. Timestamp and clock contract

### 8.1 Required relationships (sim time replay)

1. All nodes that must align use **`use_sim_time: true`**.
2. Player publishes **`/clock`** advancing with bag message times (`ros2 bag play --clock`).
3. Sensor **`header.stamp`** values must be **monotonic non-decreasing per topic** (allow equal stamps).
4. Logical cycle end uses ROS time ([`read_logical_physical_time_ns`](../../src/localslam/src/sensors_callbacks.cpp)); worker waits until `ros_time_is_active()` when sim time is on.
5. **Authoritative estimator state time** follows timestamp-driven `noise_driven` rules ([`docs/contracts/localslam_timing.md`](localslam_timing.md)).

### 8.2 Validation

| Check | Severity |
|-------|----------|
| Missing/zero stamps on required topics | **FATAL** (sample-based) |
| Non-monotonic stamp on a topic | **FATAL** |
| Large backward jump on `/clock` during play | **FATAL** (unsupported) |
| Stamp domain inconsistent with `/clock` (e.g. wall epoch vs sim epoch offset > threshold) | **FATAL** or **WARN** per policy table in REPORT |
| `Pred_meas_max_gap_s` exceeded in data | **WARN** (may abort cycles at runtime) |
| Startup window: no attitude before first image | **WARN** |

### 8.3 Unsupported (explicit)

- Automatic clock-domain alignment between independent hardware clocks without a priori offset manifest
- Generalized PTP/chrony correction inside replay tool
- Backward playback without full reset

Optional future manifest field: `stamp_epoch_offset_ns` applied at **recording** time, not replay correction.

---

## 9. Preflight validation specification

Operation: **`replay.sh --validate-only -c config.yaml`**

### 9.1 Metadata-only checks

- Bag URI readable; storage plugin matches
- Selected topics exist
- Topic type names match contract
- QoS / serialization format readable

### 9.2 Streaming message checks (mandatory full scan — REPLAY-B1)

Preflight must sequentially read **every message** on each **selected** topic (one or more passes over the bag, bounded memory). Metadata-only checks may reject obviously broken bags early, but **PASS** requires a complete scan of all selected streams.

- Required fields present and finite
- Stamp validity and monotonicity
- Image encoding and dimensions
- CameraInfo model and D coefficients
- IMU quaternion usable
- Range gates
- Altitude field (`relative` or pressure conversion bounds)
- Frequency estimates

### 9.3 Configuration cross-checks

- Profile vs streams declared
- `Calibration_source` vs CameraInfo presence
- LocalSLAM vs GlobalSLAM `Mono_cam_*` consistency when profile C
- `Altitude_input_mode` vs altitude stream exclusivity
- `Speed_update` vs body velocity stream

### 9.4 Severity

| Severity | Behavior |
|----------|----------|
| **FATAL** | Exit non-zero; no launch |
| **WARN** | Print remediation; continue only with `--force-warnings` (B1 decision) |
| **INFO** | Observations |

Prefer **streaming** inspection (rosbag2 Python API or `ros2 bag play` dry hooks) — do not load entire bag into RAM.

---

## 10. Operator replay configuration example

See [`tools/rosbag_replay/config/example_replay.yaml`](../../tools/rosbag_replay/config/example_replay.yaml).

CLI (planned):

```bash
tools/rosbag_replay/replay.sh \
  --config tools/rosbag_replay/config/example_replay.yaml \
  --rate 0.5 \
  --validate-only
```

---

## 11. Versioning

Increment **minor** for backward-compatible additions; **major** for breaking topic or field requirements.

Acquisition tools should record:

```yaml
vslam_dataset_contract: vslam-dataset-contract/1.0.0
profile: localslam_no_velocity
```

in bag metadata or sidecar README.

---

## 12. Changelog

| Version | Notes |
|---------|--------|
| 1.0.0 | Initial external contract (REPLAY-A2); post-D3 timestamp-driven LocalSLAM |