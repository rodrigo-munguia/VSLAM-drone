# ROS 2 UAV SLAM dataset contract v1.0

**Status:** Implementation-ready specification pending human approval. Not an authorization to implement.  
**Contract identity:** `ros2-uav-slam-dataset/1.0.0`  
**Predecessor:** [`ros2-uav-slam-dataset-contract-v1-draft.md`](ros2-uav-slam-dataset-contract-v1-draft.md) (DATASET-CONTRACT-A1)  
**Date:** 2026-12-04  
**Audience:** UAV Accelerator (producer), VSLAM-drone (consumer), independent producers and estimators.

This document is the **shared v1 dataset law**. It is not a description of the legacy UAV test bag, LocalSLAM internals, or the current replay tool.

**Jazzy verification:** ROS 2 Jazzy `ros2bag` 0.26.x / `rosbag2_storage` `SerializedBagMessage.{recv_timestamp,send_timestamp}` and `ros2 bag play` (`--clock`, `--clock-topics`, `--clock-topics-all`) as installed under `/opt/ros/jazzy`.

---

## 0. Scope and layers

| Layer | Role |
|-------|------|
| This specification | Normative v1 target |
| Current UAV acquisition | Evidence; not the schema |
| Current VSLAM-drone replay | Consumer; not the schema |
| Legacy B1/B1c bags and stamp rewrite | **Adapters only** (§18) |

No estimator service names, opcodes, or tuning belong in a dataset.

---

## 1. Architecture (ratified)

A compliant dataset is a **portable directory**:

1. Standard ROS 2 **MCAP** bag of physical measurements (sqlite3 MAY).
2. Versioned **`dataset.yaml`** (roles, clock, capabilities, relative paths).
3. Estimator-independent **`calibration.yaml`** (ROS frames, CameraInfo-compatible intrinsics).
4. **`events.yaml`** when estimation intervals are advertised (integer nanoseconds).

Playback of v1 datasets MUST be ordinary `ros2 bag play` plus consumer remapping and consumer-side lifecycle. Future recordings MUST NOT require bag timestamp surgery.

---

## 2. Goals and non-goals

**Goals:** physical correctness; source and estimator independence; standard ROS 2 types; `ros2 bag play`; portability; reproducibility of *measurements*; explicit calibration and time; additive extensibility; human-readable YAML; minimal infrastructure.

**Non-goals:** LocalSLAM/OpenVINS/PX4 APIs as dataset semantics; every modality in every bag; stamp-rewrite as acquisition; `/slam/...` names as law; custom players; recorded services; estimator tuning; bitwise EKF determinism; stereo/GNSS as v1 roles.

---

## 3. Package layout

All paths in `dataset.yaml` MUST be relative POSIX paths from the package root. Absolute paths are **FATAL**.

```text
<dataset_id>/
  dataset.yaml          # required
  bag/                  # required rosbag2 (metadata.yaml + storage)
  calibration.yaml      # required if any capability in {monocular_visual, multi_camera, downward_range, raw_imu, attitude, tf_tree}
  events.yaml           # required if capabilities include estimation intervals or events: is set
  provenance.yaml       # optional
  integrity.yaml        # optional
```

Split calibration files MAY be used if `dataset.yaml` `calibration` points at an index that lists relative paths.

The bag MUST NOT be required to contain `/clock`, estimator outputs, or services.

**MCAP** SHOULD be used. `bag.storage` MUST be `mcap` or `sqlite3`.

Undeclared bag topics MAY exist. v1 required playback and capability checks MUST ignore them. They MUST NOT be listed under `capabilities`.

---

## 4. Manifest schema (`dataset.yaml`)

`schema_id` MUST be `ros2-uav-slam-dataset/1.0.0`.

### 4.1 Required fields

| Field | Type | Semantics |
|-------|------|-----------|
| `schema_id` | string | `ros2-uav-slam-dataset/1.0.0` |
| `dataset_id` | string | `[a-z0-9][a-z0-9._-]*` |
| `created_utc` | string | ISO-8601 UTC of the *package* |
| `source` | object | §4.3 |
| `recording` | object | §4.4 |
| `clock` | object | §7 |
| `bag` | object | `{path, storage}` |
| `calibration` | string | Relative path (required whenever §3 requires the file) |
| `sensors` | list | §4.5 |
| `capabilities` | list of strings | §11 |
| `frames` | object | §4.6 |

### 4.2 Optional fields

| Field | Type | Semantics |
|-------|------|-----------|
| `title` | string | Human title |
| `events` | string | Relative path to `events.yaml` |
| `ground_truth` | object | `{sensor_id: <id>}` |
| `integrity` | string | Relative path |
| `extensions` | map | v1 consumers MUST ignore |
| `notes` | string | Non-normative |

Unknown keys **outside** `extensions` and the tables above: **WARN**, not FATAL, unless they collide with a required field’s type.

Incompatible **major** `schema_id`: **FATAL**.  
Minor/patch of the same major: v1 consumers MUST parse known fields and WARN on unknown optional fields.

If `events` is set, `events.yaml` MUST exist and validate. If any `estimation_start` is required by the recording class or advertised intervals, `events` MUST be set.

### 4.3 `source`

```yaml
source:
  kind: hardware | webots | isaac_sim | other_sim | other
  system: "<string>"
  vehicle: "<string>"
  software_versions: {}   # optional map
```

MUST NOT claim `hardware` for purely simulated streams.

### 4.4 `recording`

```yaml
recording:
  class: complete_flight | excerpt | other
```

| `class` | Meaning |
|---------|---------|
| `complete_flight` | Continuous recording from **before takeoff** through **landing complete**. Estimation enable is **independent** of recorder start. |
| `excerpt` | Cropped or windowed bag. MUST NOT pretend to be a full mission. |
| `other` | Lab benches, non-vehicle, etc. |

`complete_flight` MUST:

- Include sensor data from before wheels-up (or equivalent) through on-ground after landing.
- NOT start the recorder at `estimation_start`.
- If the mission specifies “SLAM after target altitude and stable hover”, encode that **only** as events (`altitude_reached`, `hover_established`, `estimation_start`). The bag still contains the climb.

`excerpt` MUST NOT be rejected for missing takeoff/landing. `complete_flight` rules MUST NOT be imposed on unrelated cropped datasets.

### 4.5 `sensors[]`

| Field | Type | Req | Semantics |
|-------|------|-----|-----------|
| `id` | string | MUST | Unique |
| `role` | string | MUST | §9 |
| `topic` | string | MUST | Fully qualified bag topic |
| `type` | string | MUST | ROS 2 type string |
| `frame` | string | MUST | Expected `header.frame_id` (`tf_static` MAY use `frames.body`) |
| `parent_frame` | string | SHOULD | Mount parent |
| `calibration_ref` | string | role-dependent | Key in `calibration.yaml` |
| `qos_reliability` | string | MAY | `reliable` \| `best_effort` |
| `altitude` | object | MUST if role `relative_altitude` | §9.8 |
| `pair` | string | SHOULD if role `camera_info` | `id` of the image sensor |

Multiple sensors MAY share a `role`. Consumers MUST select by `id` when more than one exists.

`calibration_ref` MUST be set for roles `monocular_camera`, `camera_info`, `downward_range`, `raw_imu`, `attitude`. `camera_info` and its image MUST share the same `calibration_ref`.

### 4.6 `frames`

```yaml
frames:
  body: base_link
  world: odom
  convention:
    body: flu
    world: enu
    camera_optical: ros_optical
```

`convention.body` MUST be `flu` (REP-103) for the **published ROS messages**. `frd`/`ned` MUST NOT be the on-the-wire convention.

---

## 5. Lifecycle (`events.yaml`) — ratified

Normative representation: **`events.yaml`**. CSV is a non-normative export. An optional ROS event topic and custom messages are **deferred** (MUST NOT be required in v1).

### 5.1 File

```yaml
schema_id: ros2-uav-slam-events/1.0.0
clock_domain: acquisition
events:
  - time_ns: 96660288000
    type: estimation_start
    interval_id: 0
  - time_ns: 307684317000
    type: estimation_stop
    interval_id: 0
```

| Field | Rule |
|-------|------|
| `schema_id` | MUST be `ros2-uav-slam-events/1.0.0` |
| `clock_domain` | MUST equal `dataset.yaml` `clock.acquisition.name` |
| `time_ns` | MUST be a non-negative **integer nanosecond** count on the acquisition clock (same epoch as `header.stamp`) |
| `type` | §5.2 |
| `interval_id` | MUST be an integer ≥ 0 for `estimation_start` / `estimation_stop` |

Decimal seconds MUST NOT appear. `time_unit` MUST NOT appear.

### 5.2 Types

| `type` | Kind | Meaning |
|--------|------|---------|
| `estimation_start` | interval | Intended start of estimation |
| `estimation_stop` | interval | Intended end of that interval |
| `takeoff_start` | info | Vehicle begins leaving ground |
| `altitude_reached` | info | Target altitude first reached |
| `hover_established` | info | Settled hover (producer criterion) |
| `mission_start` | info | Horizontal mission begins |
| `landing_start` | info | Descent begins |
| `landing_complete` | info | On ground |

Unknown types with prefix `x_`: ignore. Other unknown types: **WARN**.

The dataset MUST NOT encode enable/reset opcodes, `Visual_update`, convergence, or failure.

### 5.3 Intervals

- Each `interval_id` MUST appear in exactly one start and one stop.
- `time_ns(stop) >= time_ns(start)` for that id.
- Intervals MUST **not overlap**: `start_j >= stop_i` for `interval_id` j > i.
- `interval_id` values SHOULD be 0,1,2,… in start-time order.
- Event times MUST lie within the acquisition span of at least one non-`tf_static` advertised sensor (tolerance 1 000 000 ns).

For LocalSLAM consumers, `estimation_start` means LocalSLAM **and visual estimation** start together. Other estimators map the same event themselves.

### 5.4 Deterministic order

Canonical order is:

1. `time_ns` ascending.
2. At equal `time_ns`, `type` rank:  
   `takeoff_start` < `altitude_reached` < `hover_established` < `estimation_start` < `mission_start` < `estimation_stop` < `landing_start` < `landing_complete` < `x_*`.
3. Then `interval_id` ascending.
4. Then YAML list order (MUST already match 1–3; validators MAY rewrite in memory, MUST WARN if the file is unsorted).

If `hover_established` and `estimation_start` share `time_ns`, hover MUST sort first (rank).

`complete_flight` datasets that document hover-then-SLAM MUST include `hover_established` at or before `estimation_start` for that mission (MAY share `time_ns`).

---

## 6. Physical transforms

### 6.1 Definition of `T_parent_child`

Let child points be column vectors in the child frame. Then:

\[
p_{\mathrm{parent}} = R_{\mathrm{parent}\leftarrow\mathrm{child}}\, p_{\mathrm{child}} + t_{\mathrm{parent}\leftarrow\mathrm{child}}
\]

YAML:

```yaml
T_parent_child:
  translation_m: [tx, ty, tz]     # t_parent←child: child origin expressed in parent (metres)
  rotation_xyzw: [qx, qy, qz, qw] # unit Hamilton quaternion of R_parent←child
```

- Quaternion rotates **child-frame vectors into parent** (same as ROS TF: transform **child → parent**).
- \( \|q\| = 1 \) within \(10^{-6}\). Hamilton, `xyzw`, right-handed.
- \( R \) is the unique rotation for that quaternion (standard ROS `tf2` conversion).
- This is the pose of the **child frame in the parent**, identical to `lookupTransform(target=parent, source=child)` / `TransformStamped` with `header.frame_id = parent`, `child_frame_id = child`.

A rotation matrix MAY be given as `rotation_matrix_row_major` (9 floats, rows of \(R\)). If both exist they MUST match within \(10^{-8}\).

### 6.2 Numerical example (nadir optical camera)

UAV-style downward camera, FLU `base_link`, ROS optical child (`x` right, `y` down, `z` forward along the beam):

\[
R_{\mathrm{parent}\leftarrow\mathrm{optical}} =
\begin{bmatrix}
0 & 1 & 0 \\
1 & 0 & 0 \\
0 & 0 & -1
\end{bmatrix}
,\quad
t_{\mathrm{parent}\leftarrow\mathrm{optical}} = (0,\,0,\,-0.048)\,\mathrm{m}
\]

Columns of \(R\) are optical basis vectors in FLU: \(+\hat{x}_{\mathrm{opt}}\to +Y\), \(+\hat{y}_{\mathrm{opt}}\to +X\), \(+\hat{z}_{\mathrm{opt}}\to -Z\) (nadir).

Quaternion `rotation_xyzw`: **`[0.7071067811865475, 0.7071067811865475, 0.0, 0.0]`** (180° about \((1,1,0)/\sqrt{2}\)).

Off-axis points:

| \(p_{\mathrm{optical}}\) (m) | \(p_{\mathrm{base\_link}} = R p + t\) (m) |
|------------------------------|-------------------------------------------|
| \((0, 0, 3)\) | \((0, 0, -3.048)\) |
| \((1, 0, 3)\) | \((0, 1, -3.048)\) |
| \((0, 1, 3)\) | \((1, 0, -3.048)\) |

Range co-located with this camera uses the **same** `T_parent_child`. Beam axis in the sensor frame MUST be \(+\hat{z}_{\mathrm{optical}} = (0,0,1)\). That axis in the parent is \(R(0,0,1)=(0,0,-1)\) (FLU down).

### 6.3 TF equivalence

If `tf_static` is recorded, each `TransformStamped` MUST satisfy §6.1 for `header.frame_id` → `child_frame_id`.

`tf_static` **stamp exception:** `header.stamp` MAY be zero. Monotonicity and nonzero-stamp rules **MUST NOT** apply to `tf_static`.

---

## 7. Time and clocks

### 7.1 Three times (Jazzy)

| Time | What it is | Jazzy source |
|------|------------|--------------|
| **Acquisition stamp** | Physical sample time | Message `header.stamp` (and `events.yaml` `time_ns`) |
| **Bag storage / playback timeline** | Order and pacing of recorded messages | `SerializedBagMessage.recv_timestamp` (ns). `send_timestamp` is publisher time if stored; else copied from recv |
| **Player ROS logical time** | `/clock` for `use_sim_time` | **Not** derived from `header.stamp`. `ros2 bag play --clock [Hz]` publishes `PlayerClock` along the **bag playback timeline**. `--clock-topics-all` publishes `/clock` immediately before each replayed message using that message’s **bag timestamp** |

Standard playback therefore uses **storage timestamps** for `/clock`. Estimators that use `header.stamp` as measurement time and `/clock` as “now” require those two times to share a **compatible epoch and scale** with only a **physically meaningful** offset (transport delay), not a different calendar.

### 7.2 Manifest `clock`

```yaml
clock:
  acquisition:
    name: acquisition
    epoch: arbitrary          # arbitrary | unix_utc | px4_boot | sim_zero
    stamp_field: header.stamp
  bag_storage:
    field: recv_timestamp
    relation_to_acquisition: transport_delay
    # transport_delay | copied_from_header
  playback:
    player_clock_follows: bag_storage
```

`relation_to_acquisition`:

| Value | Meaning | v1 native? |
|-------|---------|------------|
| `transport_delay` | recv − header is recording/transport latency | Yes |
| `copied_from_header` | Producer set recv = header (allowed, not required) | Yes |

A third state **incompatible epochs** (e.g. Unix recv vs boot-time headers) is **not a valid v1 dataset**. That is the legacy-adapter case.

### 7.3 Compatibility (mandatory for v1)

Let \(\Delta = t_{\mathrm{recv}} - t_{\mathrm{header}}\) per message on advertised non-`tf_static` topics.

1. All advertised sensors MUST share **one** acquisition epoch and SI second scale.
2. Static inter-sensor hardware offsets MUST be applied **at recording**.
3. Median \(\Delta\) MUST lie in \([-0.05, 2.0]\) seconds (transport/buffering). Outside that: **FATAL** (epoch mismatch), unless `copied_from_header` and \(\lvert\Delta\rvert < 1\,\mathrm{ms}\).
4. `header.stamp` MUST be the estimation time. Consumers MUST NOT use recv time as a measurement stamp.
5. When using `use_sim_time`, `/clock` follows the bag timeline. Compatible \(\Delta\) keeps logical “now” near measurement stamps; large epoch mismatch makes `/clock` unusable with headers — **not a reason to rewrite stamps in normal acquisition**.
6. Bags MUST NOT be required to contain `/clock`. If `/clock` is present, players using `--clock*` SHOULD exclude it (Jazzy `--clock` already excludes bag `/clock`).
7. Ground-truth stamps MUST use the same acquisition clock as sensors if GT is advertised.

### 7.4 Integrity: reset vs reorder vs async

| Phenomenon | Definition | Dataset severity |
|------------|------------|------------------|
| **Clock reset** | Backward jump of `header.stamp` on one topic \(> 1\,\mathrm{s}\), or a later stamp earlier than the topic’s first stamp by \(> 1\,\mathrm{s}\) | **FATAL** for v1 |
| **Transport reorder** | Isolated backward `header.stamp` on one topic \(< 50\,\mathrm{ms}\) | **WARN**; not FATAL |
| **Cross-topic asynchrony** | Different topics interleaved; range vs image skew | **INFO**; WARN if median \|t_image − t_range\| exceeds `max_association_skew_ns` when that field is set (default 50 ms WARN, 1 s **WARN** not FATAL — association is a consumer problem) |
| **Equal stamps** | Allowed | INFO |
| **Zero stamp** | On required non-`tf_static` streams | **FATAL** |
| **Latency** | Nonzero \(\Delta\) | INFO if §7.3 holds |

Per-topic `header.stamp` SHOULD be non-decreasing. A **single** small inversion is WARN. A **run** of inversions or any inversion \(> 1\,\mathrm{s}\) is treated as reset → FATAL.

**Consumer-specific** limits (e.g. LocalSLAM `Pred_meas_max_gap_s`, latest-value overwrites at high rate) are **PROFILE_INCOMPATIBLE** or runtime WARN, not dataset FATAL.

### 7.5 Directly replayable

A v1 dataset is directly replayable iff §7.3 holds and `ros2 bag play --clock-topics-all` (or `--clock`) yields monotonic `/clock` on the bag timeline without consumer affine remaps of `header.stamp`.

---

## 8. Calibration (`calibration.yaml`)

`schema_id`: `ros2-uav-slam-calibration/1.0.0`.

Forbidden: `Mono_cam_2_robot_*`, estimator `PAR` names, Kalibr-only files without ROS frames.

```yaml
schema_id: ros2-uav-slam-calibration/1.0.0
body_frame: base_link
tf_authority: file          # file | bag | both
intrinsics_authority: both  # file | camera_info | both
sensors: { ... }
```

| Authority | Rule |
|-----------|------|
| `tf_authority: file` | `T_parent_child` in this file is authoritative |
| `bag` | `tf_static` is authoritative |
| `both` | MUST agree within \(10^{-6}\) rad / \(10^{-6}\) m else **FATAL** |

v1 **requires** `calibration.yaml` for visual/range/IMU mounts (open A1 question **resolved:** file-only CameraInfo+TF without this file is **not** v1). `intrinsics_authority: camera_info` still requires the file’s size/K/D to match the bag.

### 8.1 Camera block (`calibration_ref`)

| Field | Req | Semantics |
|-------|-----|-----------|
| `model` | MUST | `pinhole` |
| `image_geometry` | MUST | `raw` \| `rectified` |
| `width`, `height` | MUST | pixels |
| `fx`, `fy`, `cx`, `cy` | MUST | pinhole; for `raw` these are \(K\); for `rectified` they MUST match \(P\) (fx, fy, cx, cy) |
| `distortion_model` | MUST | `none` \| `plumb_bob` \| `equidistant` \| `rational_polynomial` |
| `D` | MUST | coefficients; empty if `none` |
| `optical_frame` | MUST | ROS optical |
| `parent_frame` | MUST | |
| `T_parent_child` | MUST | §6, child = optical |
| `intrinsics_in_bag` | MUST | bool |

`raw`: consumers MUST use \(K\) and \(D\). Non-zero \(D\) with `none` is FATAL.  
`rectified`: `D` MUST be all zeros (or `none`); consumers MUST use \(P\) from CameraInfo when `intrinsics_authority` includes `camera_info`, and those \(P\) values MUST match `fx,fy,cx,cy`.

If file and CameraInfo both apply, \(K\)/ \(P\)/ \(D\) MUST agree within \(10^{-3}\) px and \(10^{-6}\) relative on \(D\).

Unsupported distortion for a given estimator is **PROFILE_INCOMPATIBLE**.

Two resolutions on one mount: two camera `id`s, **identical** `T_parent_child` ( \(10^{-9}\) rot / \(10^{-6}\) m ), distinct width/height/K, distinct CameraInfo topics.

### 8.2 Range block

| Field | Semantics |
|-------|-----------|
| `quantity` | `slant_range` (along `axis_in_sensor`) |
| `frame` | Sensor frame of the origin (often optical) |
| `parent_frame` | |
| `T_parent_child` | Pose of **range sensor frame** in parent (§6). If co-located with a camera, MUST match that camera’s `T_parent_child` |
| `axis_in_sensor` | Unit vector of the beam in `frame` |
| `min_range_m`, `max_range_m` | Copied to / agreed with message fields |
| `invalid_policy` | `omit` \| `nan` \| `message_oor` |

`altitude_proxy` is **not** a v1 range quantity.

### 8.3 IMU / AHRS

| Field | Semantics |
|-------|-----------|
| `imu_frame` | gyro/accel frame |
| `orientation_frame` | quaternion frame if present |
| `orientation_convention` | `enu_flu` |
| `quantity` | `raw_imu` \| `ahrs_orientation` \| `both` |
| `T_parent_child` | SHOULD; identity if `frame == body` |

AHRS MUST NOT be labeled `raw_imu`. Truth MUST NOT be labeled `ahrs_orientation`.

---

## 9. Sensor roles and measurements

Roles are semantic. Topic names are not the contract.

| Role | Type |
|------|------|
| `monocular_camera` | `sensor_msgs/msg/Image` |
| `camera_info` | `sensor_msgs/msg/CameraInfo` |
| `raw_imu` | `sensor_msgs/msg/Imu` |
| `attitude` | `sensor_msgs/msg/Imu` (valid `orientation`) |
| `downward_range` | `sensor_msgs/msg/Range` |
| `fluid_pressure` | `sensor_msgs/msg/FluidPressure` |
| `relative_altitude` | `mavros_msgs/msg/Altitude` |
| `body_velocity` | `geometry_msgs/msg/TwistWithCovarianceStamped` |
| `tf_static` | `tf2_msgs/msg/TFMessage` |
| `ground_truth_odometry` | `nav_msgs/msg/Odometry` |

### 9.1 Image

SHOULD `mono8`. Stamp = acquisition/exposure. `frame_id` = optical. Size MUST match calibration. Compressed-only visual is **not** v1 (`monocular_visual`).

### 9.2 CameraInfo

Standard message. Pair via `pair:` / shared `calibration_ref`. Latched info MAY repeat.

### 9.3 Raw IMU

rad/s, m/s² in `imu_frame`. `orientation` MAY be invalid (`covariance[0] = -1`).

### 9.4 Attitude

ENU-FLU quaternion, finite, \(\lvert\|q\|-1\rvert < 10^{-3}\). Not truth.

### 9.5 Range (ROS + physical)

`sensor_msgs/Range` (Jazzy `Range.msg`):

- `range` in **metres**.
- Header stamp = time the ranger returned the reading.
- **Validity (dataset, ROS):** if `min_range < max_range`, a sample is **invalid** when `range < min_range` **or** `range > max_range` (message: “should be discarded”). Valid samples satisfy **`min_range ≤ range ≤ max_range`**. Non-finite `range` (except REP-117 ±Inf on binary rangers) is invalid.
- If `min_range == max_range`, REP-117 ±Inf applies; not a metric SLAM range in v1.

Invalid samples SHOULD be **omitted** (`invalid_policy: omit`) or left in the bag with out-of-range values (consumers discard). Either is valid **data**.

**Not** dataset law: LocalSLAM exclusive association `(Range_assoc_min_m, Range_assoc_max_m)` or `Range_init_min_m`. Those are consumer filters.

Mounting MUST be `T_parent_child` + `axis_in_sensor`. “Downward” means the beam axis in the **body** is near −Z only if \(R \cdot \mathrm{axis} \approx (0,0,-1)\). Camera-boresight lasers MUST still set optical +Z.

`field_of_view` is the validity arc about the sensor **x-axis** per the message; producers SHOULD set it; it does not replace `axis_in_sensor`.

### 9.6 Fluid pressure

Absolute **pascal** unless `extensions` says otherwise.

### 9.7 Relative altitude

Message field used: **`relative`**, metres, positive **up**.

MUST set on the sensor entry:

```yaml
altitude:
  quantity: relative_height
  source: isaac_world_z | baro_mavros_relative | other
  reference: takeoff | local_origin | unknown
  positive: up
  field: relative
```

Mixing Isaac world \(z\) and barometric relative without `source` is **FATAL**. Conversion from pressure is a consumer or a separate `fluid_pressure` stream.

### 9.8 Body velocity

Body FLU m/s unless `frame` says otherwise.

### 9.9 Ground truth

`child_frame_id` SHOULD be `base_link`. MUST NOT enter the estimator. Optional.

Recorded `header.frame_id` and declared world/body conventions (§6) are authoritative for the **producer** navigation frame. That frame **need not** coincide with an estimator’s local initialization reference (e.g. gravity-aligned SLAM `odom` at `system_init`).

The producer is **not** required to know or publish each consumer’s estimator reference. **Evaluation consumers** that compare trajectories MUST establish a documented, fixed reference transform from recorded ground truth into the estimator’s published navigation frame (or the inverse for visualization), using initialization-era semantics where available. **Raw position differences between unrelated frames are not valid trajectory-accuracy metrics.**

---

## 10. Capability profiles

Dataset `capabilities` are facts. Consumer views are requirements.

| Capability | Requires |
|------------|----------|
| `monocular_visual` | ≥1 `monocular_camera` + matching `camera_info` + camera calibration |
| `multi_camera` | ≥2 `monocular_camera` ids |
| `attitude` | `attitude` |
| `raw_imu` | `raw_imu` |
| `downward_range` | `downward_range` + range calibration |
| `relative_altitude` | `relative_altitude` + `altitude` object |
| `barometric_pressure` | `fluid_pressure` |
| `body_velocity` | `body_velocity` |
| `ground_truth` | `ground_truth_odometry` |
| `tf_tree` | `tf_static` and/or complete `T_parent_child` with `tf_authority` |

Advertising a capability without streams: **FATAL**.  
Streams present but capability omitted: **WARN**.  
Requested consumer view missing a capability: **PROFILE_INCOMPATIBLE**.

Informative views: velocity-free LocalSLAM needs `monocular_visual` + `attitude` + `downward_range` + (`relative_altitude` ∨ `barometric_pressure`); OpenVINS-like needs `monocular_visual` + `raw_imu`.

Profile-specific **timing** (min Hz, max gap) is **not** a dataset FATAL. Validators MAY WARN (e.g. camera median \(< 5\,\mathrm{Hz}\) for `monocular_visual`). Consumers MAY refuse as PROFILE_INCOMPATIBLE.

---

## 11. Producer and consumer

**Producer MUST:** correct SI measurements; one acquisition clock; apply time offsets before record; portable relative sidecars; honest capabilities; `estimation_*` on acquisition ns; GT not a measurement; producer checks §12.

**Producer SHOULD:** `tf_static`; CameraInfo; MCAP; omit invalid range.

**Consumer MUST:** preflight; select sensor `id`s; remap to *its* topics; convert \(T\) to internal Euler/Kalibr; implement lifecycle; standard play + `/clock` when using sim time; keep outputs out of the dataset package.

**Consumer MUST NOT:** mutate published datasets as normal acquisition; treat legacy B1 as schema; put service opcodes in shared files.

---

## 12. Acceptance checks

| Severity | Meaning |
|----------|---------|
| **FATAL** | Not a v1 dataset |
| **PROFILE_INCOMPATIBLE** | Valid dataset; this consumer view cannot run |
| **WARN** | Playable; MUST report |
| **INFO** | Statistics |

**FATAL:** unreadable bag/manifest; bad `schema_id` major; absolute paths; missing required files; topic/type mismatch for declared sensors; calibration/TF/CameraInfo disagreement; clock epoch incompatibility; clock reset; zero stamps on required streams; unpaired estimation intervals; overlapping intervals; `complete_flight` that starts after takeoff or ends before landing (when those info events exist, they MUST bound the bag span); capability lie.

**Not FATAL:** cross-topic asynchrony; transport latency; undeclared extra topics; `tf_static` zero stamp; isolated &lt;50 ms reorder; estimator gap limits.

---

## 13. Versioning

SemVer in `schema_id`. Major = breaking. Minor = additive optional fields / `x_` events. v1 consumers ignore `extensions` and unknown optionals (WARN). Unknown roles: WARN unless listed in `capabilities` (then FATAL if unimplemented in the *validator’s* role table — v1 validators MUST know §9 roles only).

---

## 14. Complete example package

Illustrative topics. **Not** a requirement to use these names.

```text
example_complete_flight_v1/
  dataset.yaml
  calibration.yaml
  events.yaml
  bag/
    metadata.yaml
    example_complete_flight_v1_0.mcap
```

### `dataset.yaml`

```yaml
schema_id: ros2-uav-slam-dataset/1.0.0
dataset_id: example_complete_flight_v1
title: "Example v1 complete-flight package (not the legacy B1 bag)"
created_utc: "2026-12-04T20:00:00Z"
source:
  kind: isaac_sim
  system: example_producer
  vehicle: iris
recording:
  class: complete_flight
clock:
  acquisition:
    name: acquisition
    epoch: arbitrary
    stamp_field: header.stamp
  bag_storage:
    field: recv_timestamp
    relation_to_acquisition: transport_delay
  playback:
    player_clock_follows: bag_storage
bag:
  path: bag
  storage: mcap
calibration: calibration.yaml
events: events.yaml
frames:
  body: base_link
  world: odom
  convention:
    body: flu
    world: enu
    camera_optical: ros_optical
capabilities:
  - monocular_visual
  - multi_camera
  - raw_imu
  - attitude
  - downward_range
  - relative_altitude
  - ground_truth
  - tf_tree
sensors:
  - id: cam_hd
    role: monocular_camera
    topic: /sensors/cam_hd/image
    type: sensor_msgs/msg/Image
    frame: cam_nadir_optical
    parent_frame: base_link
    calibration_ref: cam_shared_mount
  - id: cam_hd_info
    role: camera_info
    topic: /sensors/cam_hd/camera_info
    type: sensor_msgs/msg/CameraInfo
    frame: cam_nadir_optical
    parent_frame: base_link
    calibration_ref: cam_shared_mount
    pair: cam_hd
  - id: cam_qvga
    role: monocular_camera
    topic: /sensors/cam_qvga/image
    type: sensor_msgs/msg/Image
    frame: cam_nadir_optical
    parent_frame: base_link
    calibration_ref: cam_qvga
  - id: cam_qvga_info
    role: camera_info
    topic: /sensors/cam_qvga/camera_info
    type: sensor_msgs/msg/CameraInfo
    frame: cam_nadir_optical
    parent_frame: base_link
    calibration_ref: cam_qvga
    pair: cam_qvga
  - id: imu0
    role: raw_imu
    topic: /sensors/imu
    type: sensor_msgs/msg/Imu
    frame: base_link
    parent_frame: base_link
    calibration_ref: imu0
  - id: ahrs0
    role: attitude
    topic: /sensors/ahrs
    type: sensor_msgs/msg/Imu
    frame: base_link
    parent_frame: base_link
    calibration_ref: ahrs0
  - id: range0
    role: downward_range
    topic: /sensors/range
    type: sensor_msgs/msg/Range
    frame: cam_nadir_optical
    parent_frame: base_link
    calibration_ref: range0
  - id: alt0
    role: relative_altitude
    topic: /sensors/altitude
    type: mavros_msgs/msg/Altitude
    frame: base_link
    parent_frame: base_link
    altitude:
      quantity: relative_height
      source: isaac_world_z
      reference: local_origin
      positive: up
      field: relative
  - id: gt0
    role: ground_truth_odometry
    topic: /eval/truth/odom
    type: nav_msgs/msg/Odometry
    frame: odom
  - id: tf0
    role: tf_static
    topic: /tf_static
    type: tf2_msgs/msg/TFMessage
    frame: base_link
ground_truth:
  sensor_id: gt0
```

`cam_hd` and `cam_qvga` share optical frame `cam_nadir_optical` (same mount, two readouts).

### `calibration.yaml`

Shared mount transform \(T\) as §6.2.

```yaml
schema_id: ros2-uav-slam-calibration/1.0.0
body_frame: base_link
tf_authority: both
intrinsics_authority: both
sensors:
  cam_shared_mount:
    model: pinhole
    image_geometry: raw
    width: 1280
    height: 720
    fx: 910.1
    fy: 910.1
    cx: 640.0
    cy: 360.0
    distortion_model: none
    D: []
    optical_frame: cam_nadir_optical
    parent_frame: base_link
    T_parent_child:
      translation_m: [0.0, 0.0, -0.048]
      rotation_xyzw: [0.7071067811865475, 0.7071067811865475, 0.0, 0.0]
      rotation_matrix_row_major: [0.0, 1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, -1.0]
    intrinsics_in_bag: true
  cam_qvga:
    model: pinhole
    image_geometry: raw
    width: 480
    height: 270
    fx: 341.27
    fy: 341.27
    cx: 240.0
    cy: 135.0
    distortion_model: none
    D: []
    optical_frame: cam_nadir_optical
    parent_frame: base_link
    T_parent_child:
      translation_m: [0.0, 0.0, -0.048]
      rotation_xyzw: [0.7071067811865475, 0.7071067811865475, 0.0, 0.0]
      rotation_matrix_row_major: [0.0, 1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, -1.0]
    intrinsics_in_bag: true
  range0:
    quantity: slant_range
    frame: cam_nadir_optical
    parent_frame: base_link
    T_parent_child:
      translation_m: [0.0, 0.0, -0.048]
      rotation_xyzw: [0.7071067811865475, 0.7071067811865475, 0.0, 0.0]
    axis_in_sensor: [0.0, 0.0, 1.0]
    min_range_m: 0.1
    max_range_m: 150.0
    invalid_policy: omit
  imu0:
    imu_frame: base_link
    orientation_frame: base_link
    orientation_convention: enu_flu
    quantity: raw_imu
    T_parent_child:
      translation_m: [0.0, 0.0, 0.0]
      rotation_xyzw: [0.0, 0.0, 0.0, 1.0]
  ahrs0:
    imu_frame: base_link
    orientation_frame: base_link
    orientation_convention: enu_flu
    quantity: ahrs_orientation
    T_parent_child:
      translation_m: [0.0, 0.0, 0.0]
      rotation_xyzw: [0.0, 0.0, 0.0, 1.0]
```

`tf_static` MUST publish `base_link` → `cam_nadir_optical` equal to this \(T\) (`header.stamp` MAY be 0).

### `events.yaml`

```yaml
schema_id: ros2-uav-slam-events/1.0.0
clock_domain: acquisition
events:
  - time_ns: 65656000000
    type: takeoff_start
  - time_ns: 93748000000
    type: altitude_reached
  - time_ns: 96660288000
    type: hover_established
  - time_ns: 96660288000
    type: estimation_start
    interval_id: 0
  - time_ns: 96660288000
    type: mission_start
  - time_ns: 307684317000
    type: estimation_stop
    interval_id: 0
  - time_ns: 310000000000
    type: landing_start
  - time_ns: 359252000000
    type: landing_complete
```

Times are examples of a complete flight (recorder already running before `takeoff_start`). `estimation_start` is independent of recording start.

---

## 15. Compatibility with current implementations

**UAV Accelerator (`9f2f3329`):** ROS types, camera YAML, range envelope, FRD→FLU IMU, MCAP, `start_slam` *intent*, preflight rates — useful. Missing portable package, `events.yaml` ns, declared clocks, quaternion \(T\), separate `raw_imu` vs `attitude` in a manifest. SIH stamp jumps remain **non-v1** until removed at record time.

**VSLAM-drone:** `ros2 bag play` + remaps match. LocalSLAM-centric topic maps, Euler manifests, stamp rewrite, `flight_events.csv` parsers are **adapters**.

---

## 16. Acquisition migration (summary)

Emit package layout; `events.yaml` from plan marks in **header** ns; export \(T\) as quaternion; dual camera ids; `transport_delay` clocks; continuous stamps; range \(T\)+axis; altitude `source`; never require bag `/clock`. Full producer list: [`ros2-uav-slam-dataset-producer-v1-checklist.md`](ros2-uav-slam-dataset-producer-v1-checklist.md).

---

## 17. Replay migration (summary)

Read `dataset.yaml`; remap by `id`; convert \(T\)→internal Euler with tests; map `estimation_*` to LocalSLAM enable; keep prepare-dataset behind `legacy_adapter`; distinguish FATAL vs PROFILE_INCOMPATIBLE; play with `--clock-topics-all` or `--clock` **without** assuming `/clock` equals `header.stamp`.

---

## 18. Legacy adapter

B1/B1c bags + `flight_events.csv` MAY be wrapped into a derived package tagged `extensions.legacy_adapter: uav_b1_2026`. Stamp rewrite MAY occur **only** there. Validators MUST NOT treat that as v1 acquisition.

---

## 19. Decisions resolved in v1

| Topic | Resolution |
|-------|------------|
| Events format | `events.yaml`, integer `time_ns` only |
| ROS event topic | Deferred; not required |
| `tf_authority` | MUST be declared; `both` requires numerical agreement |
| Calibration file | Required for visual/range/IMU (not CameraInfo-only) |
| Altitude | `altitude.source` + `reference` + `field: relative` |
| Range validity | ROS inclusive discard rule; not LocalSLAM exclusive gates |
| Player clock | Bag `recv_timestamp` timeline (Jazzy) |
| Compressed images / stereo / GNSS | v1.1 |
| CSV events | Non-normative export |

## 20. Unresolved (does not block v1 implementation)

1. **Canonical git copy** of this file (VSLAM-drone vs UAV Accelerator vs a joint docs repo). Implementations MUST version against `schema_id`, not the path.
2. Editorial home for a future LocalSLAM *consumer profile* derived from working-tree `rosbag-dataset-contract.md`.

No unresolved item blocks producing or consuming a v1 package once this text is approved.

---

*Implementation remains unauthorized until human approval.*
