# ROS 2 UAV SLAM dataset contract (v1 draft)

**Status:** Architectural draft for human review. Not authorized for implementation.  
**Contract identity:** `ros2-uav-slam-dataset/1.0.0-draft`  
**Date:** 2026-12-04  
**Audience:** UAV Accelerator (producer), VSLAM-drone (consumer), independent producers and estimators.

This document defines the **desired long-term dataset architecture**. It is **not** a description of the current test bag, the current replay tool, or LocalSLAM internal parameters.

---

## Inspection record

Read-only inspection for this draft:

| Repository | HEAD | Notes |
|------------|------|--------|
| VSLAM-drone (`EKF-MonoSLAM-Range-To-Base`) | `47db73ba` (2026-12-04, `OpenCV single thread conf`) | Branch `main`. Working tree includes **non-authoritative** replay tooling, `docs/contracts/rosbag-dataset-contract.md` (LocalSLAM-centric), and REPLAY-B3a.5 estimator/launch edits. Those changes **MUST NOT** constrain this contract. |
| UAV Accelerator | `9f2f3329` (2026-12-02, `fix(uav_slam): keep the reference recorder running…`) | Branch `feature/slam-benchmark-scoring`. Working-tree edits to `slam_demo.sh` / `slam_replay.sh` treated as **current acquisition**, not normative future acquisition. |

Committed production interfaces used as **requirement evidence** (sensor message types, frame conventions, lifecycle *intent*), not as the dataset schema.

---

## Five-layer distinction

| Layer | What it is | Role in this draft |
|-------|------------|-------------------|
| **1. Ideal future contract** | This document | Normative target |
| **2. Current acquisition** | UAV Accelerator `sensors.launch.py`, relays, `slam_demo.sh none`, PX4/Isaac clocks, `/slam/*` names, `flight_events.csv` | Evidence of physical needs and pitfalls |
| **3. Current replay** | VSLAM-drone `tools/rosbag_replay` (working tree), `ros2 bag play`, LocalSLAM remaps | Evidence of consumer needs; not the contract |
| **4. Legacy compatibility** | Prepared B1c bag, storage-timestamp rewrite, nested YAML unwrap, Euler `Mono_cam_2_robot_*` conversion | **Adapters only** |
| **5. Migration** | §§17–19 | How 2–4 move toward 1 |

The existing UAV test bag is a **legacy compatibility case**, not the reference dataset.

---

# 1. Executive architectural recommendation

A **contract-compliant dataset** is a **portable directory** containing:

1. A **standard ROS 2 bag** (MCAP recommended) of **physical measurements** on producer-chosen topic names.
2. A **versioned manifest** (`dataset.yaml`) that binds topics to **semantic sensor roles**, declares **clock domain**, **capabilities**, and relative paths.
3. An **estimator-independent calibration file** using ROS frames and CameraInfo-compatible intrinsics (not LocalSLAM Euler YAML).
4. A **sidecar lifecycle file** of intended operational events on the **same physical clock** as `header.stamp`.

**Playback** of future datasets MUST be ordinary `ros2 bag play` (configurable `--rate`, `--clock` / `--clock-topics-all`) plus consumer-side remapping and lifecycle *implementation*. Future recordings MUST NOT require bag timestamp surgery, absolute host paths, or estimator service opcodes in the dataset.

**Lifecycle** is *intent* (`estimation_start` / `estimation_stop`), not `/EKFslam/enable` or `ekf_run_service` `'v'`. Each consumer maps those events to its own APIs.

**Calibration** is physical: REP-103 body, optical camera frames, explicit range axis. Consumers convert into internal representations (including VSLAM-drone `Mono_cam_2_robot_*`).

**Capabilities** (e.g. `monocular_visual`, `attitude`, `downward_range`) are declared by the dataset. Estimator-specific profiles are **consumer views**, not dataset types.

---

# 2. Design goals and non-goals

## 2.1 Goals

The contract MUST prioritize:

- Physical measurement correctness (units, frames, validity).
- Source independence (hardware, Webots, Isaac, other ROS systems).
- Estimator independence (LocalSLAM, OpenVINS, future VIO).
- Standard ROS 2 types and `ros2 bag play`.
- Direct playback without producer-specific daemons.
- Portable relative paths.
- Reproducibility of *what was measured* (not bitwise estimator equality).
- Explicit calibration and temporal semantics.
- Extensibility by additive optional fields.
- Human-readable YAML/CSV.
- Minimal extra infrastructure.

## 2.2 Non-goals

This contract MUST NOT:

- Encode LocalSLAM, OpenVINS, or PX4 internal APIs as dataset semantics.
- Require every dataset to contain every sensor.
- Standardize the current bag-preparation timestamp rewrite.
- Standardize current `/slam/...` topic names.
- Require a custom playback scheduler or offline estimator.
- Require recorded ROS services.
- Specify estimator noise, feature thresholds, or OpenCV thread counts.
- Guarantee deterministic latest-value EKF results across hosts.
- Define a complete GNSS/RTK or stereo architecture in v1 (extension hooks only).

---

# 3. Considered alternatives and rationale

| Alternative | Decision | Rationale |
|-------------|----------|-----------|
| Bag-only, no sidecar | **Rejected** as sole representation | Services are not recorded; calibration and lifecycle would be implicit; topic names would become the schema. |
| Sidecar-only, no bag topics for calibration | **Rejected** as exclusive | CameraInfo-in-bag is standard ROS and enables `ros2 bag play` consumers that never read YAML. |
| EuRoC / ASL folder layout | **Not adopted as native** | Useful interchange; ROS 2 native bag + YAML is simpler for ROS consumers. MAY be an export. |
| Kalibr YAML as the only calibration | **Partial** | Kalibr *intrinsics/extrinsics math* MAY be imported; the dataset MUST still name ROS frames and roles. |
| Lifecycle as recorded services | **Rejected** | Not in rosbag2 by default; estimator-specific; not portable. |
| Lifecycle only as a ROS topic | **Optional complement** | Good for live dashboards; insufficient alone (eval tools, missing record allowlist). |
| Lifecycle only as `flight_events.csv` PX4-column schema | **Rejected as normative** | Couples PX4 µs, truth stamps, and stringly `start_slam: no-op`. Keep as **legacy adapter input**. |
| Storage time ≡ acquisition time | **Not required** | Receive-time storage preserves latency; consumers MUST use `header.stamp`. Forcing equality is a *legacy repair*, not an acquisition rule. |
| `/clock` stored in the bag | **MUST NOT** be required | `/clock` is a **player** artifact. Recording it invites double-clock bugs. |
| Topic names as the contract | **Rejected** | Roles in the manifest bind names. |
| LocalSLAM Euler extrinsics in the dataset | **Rejected** | Producer MUST NOT know `Euler_to_Ra2b` / `Mono_cam_2_robot_*`. |
| Custom protobuf/IDL dataset format | **Rejected for v1** | Unnecessary dependency. |

**Lifecycle recommendation:** an **external timestamped YAML file** (`events.yaml`) is the **normative** long-term representation. A ROS event topic MAY additionally be recorded. Services MUST remain consumer-only.

**Why YAML events over CSV:** typed fields, nested optional payloads, interval ids, no PX4 column. CSV MAY be generated as a view. Acquisition MAY *write* CSV and compile YAML at package close if the schema maps 1:1.

---

# 4. Normative dataset package structure

A dataset package is a directory. All references in `dataset.yaml` MUST be **relative POSIX paths** from the package root. Absolute paths MUST be rejected by validators.

```text
<dataset_id>/
  dataset.yaml                 # required manifest
  bag/                         # required rosbag2 directory (metadata.yaml + storage)
  calibration.yaml             # required if any visual or mounted sensor is advertised
  events.yaml                  # required if any estimation interval is advertised
  provenance.yaml              # optional
  integrity.yaml               # optional producer self-check
  LICENSE.txt                  # optional
```

MAY split calibration:

```text
  calibration/
    sensors.yaml               # index
    cam_nadir_480.yaml
    imu_base.yaml
    range_nadir.yaml
```

If split, `dataset.yaml` MUST point at the index file.

**Bag contents MUST** be measurement (and optional GT / `tf_static`) topics declared in the manifest. The bag MUST NOT be required to contain estimator outputs, `/clock`, or enable/reset services.

**MCAP** SHOULD be used. `sqlite3` MAY be used. The storage identifier MUST be declared.

---

# 5. Exact manifest schema

File: `dataset.yaml`  
`schema_id` MUST be `ros2-uav-slam-dataset/1.0.0` for implementations of this draft once ratified (draft consumers SHOULD accept `…/1.0.0-draft`).

### 5.1 Required fields

| Field | Type | Semantics |
|-------|------|-----------|
| `schema_id` | string | Contract identity |
| `dataset_id` | string | Stable id (`[a-z0-9][a-z0-9._-]*`) |
| `created_utc` | string | ISO-8601 UTC creation time of the *package* |
| `source` | object | See §5.3 |
| `clock` | object | See §8 |
| `bag` | object | `{ path: "bag", storage: "mcap" \| "sqlite3" }` |
| `sensors` | list | §5.4 |
| `capabilities` | list of strings | §10 |
| `frames` | object | Named frames used by sensors |

### 5.2 Optional fields

| Field | Type | Semantics |
|-------|------|-----------|
| `title` | string | Human title |
| `calibration` | string | Relative path, default `calibration.yaml` |
| `events` | string | Relative path to lifecycle file |
| `ground_truth` | object | Sensor id or topic of evaluation GT |
| `integrity` | string | Relative path to producer checksums/stats |
| `extensions` | map | Unknown keys under `extensions` MUST be ignored by v1 consumers |
| `notes` | string | Non-normative |

Unknown keys **outside** `extensions` SHOULD produce a **WARN** and MUST NOT be fatal unless they conflict with required fields.

Incompatible `schema_id` major version MUST be **FATAL** for a v1 consumer.

### 5.3 `source`

```yaml
source:
  kind: hardware | webots | isaac_sim | other_sim | other
  system: "uav_accelerator"     # free string
  vehicle: "iris"               # free string
  software_versions: {}         # optional map
```

`kind` MUST be one of the enumerants. Producers MUST NOT claim `hardware` for purely simulated streams.

### 5.4 `sensors[]` entries

Each element:

| Field | Type | Req | Semantics |
|-------|------|-----|-----------|
| `id` | string | MUST | Unique within the dataset |
| `role` | string | MUST | From §9 role vocabulary |
| `topic` | string | MUST | Bag topic (fully qualified) |
| `type` | string | MUST | ROS 2 type, e.g. `sensor_msgs/msg/Image` |
| `frame` | string | MUST | `header.frame_id` expected (or optical/body name) |
| `parent_frame` | string | SHOULD | Mount parent, typically `base_link` |
| `calibration_ref` | string | role-dependent | Key in calibration file |
| `qos_reliability` | string | MAY | `reliable` \| `best_effort` (informational) |

Multiple sensors MAY share a `role` (e.g. two cameras). Consumers MUST select by `id` or by explicit role+id policy, never by “the only camera topic in the bag” when more than one exists.

### 5.5 `frames`

```yaml
frames:
  body: base_link          # REP-103 FLU
  world: odom              # or map / enu — MUST be named
  convention: { body: flu, world: enu, camera_optical: ros_optical }
```

`convention.body` MUST be `flu` (REP-103) for new datasets. `frd`/`ned` MAY appear only in `extensions` with an explicit conversion note; they MUST NOT be the published ROS message convention.

---

# 6. Exact lifecycle representation and semantics

## 6.1 Normative file: `events.yaml`

```yaml
schema_id: ros2-uav-slam-events/1.0.0
clock_domain: acquisition          # MUST match dataset.yaml clock.name
time_unit: ns                      # ns | s
events:
  - time_ns: 96660288000
    type: estimation_start
    interval_id: "0"
  - time_ns: 307684317000
    type: estimation_stop
    interval_id: "0"
```

If `time_unit: s`, `time_s` MUST be used (decimal seconds, ≥9 fractional digits when converting from ns).

## 6.2 Event types

| `type` | Required? | Meaning |
|--------|-----------|---------|
| `estimation_start` | MUST if any estimation interval is claimed | Intended start of **estimation** on this dataset |
| `estimation_stop` | MUST pair with start | Intended end of that interval |

**Informational** (MAY, never required for contract validity):

| `type` | Meaning |
|--------|---------|
| `takeoff_start` | Vehicle begins leaving ground |
| `altitude_reached` | Target altitude first reached |
| `hover_established` | Settled hover (producer-defined criterion) |
| `mission_start` | Horizontal / waypoint mission begins |
| `landing_start` | Descent begins |
| `landing_complete` | On ground |

Producers MAY add types under `extensions` prefix `x_` (e.g. `x_geofence_enter`). v1 consumers MUST ignore unknown `x_` types and WARN on unknown types without `x_`.

## 6.3 Intervals

- `interval_id` MUST uniquely identify an interval.
- `estimation_start` / `estimation_stop` MUST nest as non-overlapping pairs (stop ≥ start).
- Multiple intervals MAY exist (restart experiments).
- Times MUST lie within the bag’s acquisition span of at least one required sensor stream (tolerance 1 ms).

## 6.4 What the dataset MUST NOT encode

- Estimator service names, opcodes, or YAML flags (`enable`, `reset`, `cmd: 118`, `Visual_update`).
- “Successful initialization”, “converged”, “failed” — those are **consumer evaluation artifacts**.
- Requirement that ground truth exist at the event time (SHOULD if GT is advertised).

## 6.5 Consumer mapping (informative)

| Dataset event | Example LocalSLAM mapping | Example OpenVINS mapping |
|---------------|---------------------------|--------------------------|
| `estimation_start` | Reset (if used) + enable; visual estimation **together** with the EKF when the consumer profile is visual LocalSLAM | Start using measurements / consider initialized window |
| `estimation_stop` | Disable loop | Stop scoring / stop using bag (estimator may still run) |

The mapping is **not** part of the dataset.

## 6.6 Optional ROS topic

If recorded, the topic SHOULD be `/dataset/events` of type `std_msgs/msg/String` (JSON payload matching one event) **or** a future shared `interfaces` message. v1 MUST still have `events.yaml`. The topic MUST use the same `header.stamp` clock domain.

---

# 7. Exact calibration representation

File: `calibration.yaml` (or split files referenced by the manifest).

**Authority:** physical ROS conventions. **Forbidden in this file:** `Mono_cam_2_robot_axis_*`, LocalSLAM `PAR` names, OpenVINS `Cam0` YAML as the *only* copy without ROS frames.

## 7.1 Top-level

```yaml
schema_id: ros2-uav-slam-calibration/1.0.0
body_frame: base_link
sensors:
  cam_nadir_480: { ... }
  range_beam: { ... }
  imu_flu: { ... }
```

Keys MUST match `sensors[].calibration_ref` / `id`.

## 7.2 Camera sensor block

| Field | Type | Req | Semantics |
|-------|------|-----|-----------|
| `model` | string | MUST | `pinhole` |
| `image_geometry` | string | MUST | `raw` \| `rectified` |
| `width`, `height` | int | MUST | Pixels |
| `fx`, `fy`, `cx`, `cy` | float | MUST | Pixels, pinhole K |
| `distortion_model` | string | MUST | `none` \| `plumb_bob` \| `equidistant` \| `rational_polynomial` |
| `D` | float list | MUST | Distortion coefficients; empty if `none` |
| `optical_frame` | string | MUST | z forward, x right, y down (ROS optical) |
| `parent_frame` | string | MUST | Usually `base_link` |
| `T_parent_optical` | object | MUST | Transform parent → optical (see §7.5) |
| `intrinsics_in_bag` | bool | MUST | Whether CameraInfo topic is authoritative |

If both bag CameraInfo and this file exist, they MUST agree within 1e-3 px / 1e-6 relative on K and D, else **FATAL**.

`image_geometry: rectified` MUST have `D` all zeros (or `none`).

v1 LocalSLAM consumers MAY **refuse** `equidistant` / `rational_polynomial` as **profile incompatibility**, not as a dataset defect.

**Same mount, different resolution:** two `id`s MUST share `parent_frame` and `T_parent_optical` (within 1e-9 / 1e-6 m) and MUST have their own width/height/K. They MUST NOT silently share one CameraInfo.

## 7.3 Range sensor block

| Field | Semantics |
|-------|-----------|
| `quantity` | `slant_range` (along `axis`) **or** `altitude_proxy` (discouraged) |
| `frame` | Sensor frame of the beam origin |
| `origin_in_parent` | meters, parent frame |
| `axis_in_sensor` | unit vector of the beam (optical +z if co-located with camera) |
| `min_range_m`, `max_range_m` | exclusive physical envelope: valid iff `min < r < max` |
| `invalid_policy` | `omit` \| `nan` \| `out_of_range_field` |

`sensor_msgs/Range.range` MUST be meters. `min_range`/`max_range` on the **message** SHOULD match this envelope.

Downward **nadir** range is `axis` ≈ body −z in FLU **only if** the producer says so. A camera-boresight laser MUST set `axis` in `camera_optical` (typically +z).

## 7.4 IMU / attitude

| Field | Semantics |
|-------|-----------|
| `imu_frame` | Frame of `angular_velocity` / `linear_acceleration` |
| `orientation_frame` | Frame of `orientation` if present (often `base_link`) |
| `orientation_convention` | `enu_flu` (ROS: quaternion rotates body into world ENU) |
| `quantity` | `raw_imu` \| `ahrs_orientation` \| `both` |

AHRS **MUST NOT** be labeled `raw_imu`. Truth orientation **MUST NOT** be labeled `ahrs_orientation`.

## 7.5 Transforms

`T_parent_child` MUST be:

```yaml
translation_m: [x, y, z]    # child origin in parent
rotation_xyzw: [x, y, z, w] # unit quaternion, parent→child, Hamilton, ROS
```

Rotation matrices MAY be supplied **in addition**; if both exist they MUST match.

**`tf_static` in the bag:** SHOULD publish the same tree. If both exist, disagreement is **FATAL**. Prefer **one authority**: `calibration.tf_authority: file | bag`.

## 7.6 Provenance

SHOULD include `method` (`datasheet` | `kalibr` | `sim_exact` | `cad` | `unknown`) and a free-text `notes` field.

---

# 8. Timestamp and clock contract

## 8.1 Clock domains (names)

| Name | Meaning |
|------|---------|
| `acquisition` | Physical time of the sample as known to the producer (required for stamps) |
| `bag_storage` | rosbag2 default timestamp (often receive/record time) |
| `player_clock` | `/clock` published by `ros2 bag play` (consumer runtime) |
| `host_wall` | POSIX wall clock (MUST NOT be used as `header.stamp` on sim datasets) |

`dataset.yaml` MUST declare:

```yaml
clock:
  name: acquisition
  epoch: arbitrary        # arbitrary | unix_utc | px4_boot | sim_zero
  stamp_field: header.stamp
  storage_time: receive_or_record   # receive_or_record | copied_from_header
  notes: "…"
```

## 8.2 Mandatory stamp rules (new datasets)

1. Every measurement message MUST set `header.stamp` to **acquisition time** in the declared domain.
2. All advertised sensors MUST share **one** acquisition domain (a documented static offset between two hardware clocks MUST be applied **at recording**, not at replay).
3. Per-topic `header.stamp` MUST be non-decreasing (equal stamps MAY occur).
4. Zero/`unspecified` stamps on required streams are **FATAL**.
5. Mid-dataset **clock resets** or backward jumps > 1 ms on a required stream are **FATAL** for new datasets.
6. Consumers MUST estimate using `header.stamp`, **never** bag storage time, **never** host wall time when `use_sim_time` is true.
7. `ros2 bag play --clock` / `--clock-topics-all` MUST be sufficient for `use_sim_time` nodes: player `/clock` MUST track **played message timestamps** as implemented by rosbag2. Producers MUST NOT require a custom clock node.
8. **Transport latency** (storage time − stamp) MAY be nonzero. That is **not** a defect.
9. **Out-of-order delivery** across topics is expected. Per-topic reverse order is **FATAL**.
10. Duplicate identical payloads MAY exist; consumers define drop policy.
11. Precision: ROS `builtin_interfaces/Time` nanoseconds. Manifest event times MUST match that resolution.
12. Ground-truth stamps MUST use the **same** acquisition domain if GT is advertised for evaluation against sensors.

## 8.3 What MUST NOT be required

- Equality of storage timestamp and `header.stamp` (the current prepare-dataset rewrite).
- Storing `/clock` in the bag.
- Estimator-specific gap compensation in the dataset.
- PX4 timesync sawtooth remaining in stamps (current SIH ~0.3 s jumps). **New datasets MUST publish a continuous acquisition clock** (as `Px4Clock` already intends on some relays). Residual undocumented jumps are **FATAL**.

## 8.4 Playback compatibility (mandatory)

A dataset is **directly replayable** iff:

- `header.stamp` domain is internally consistent;
- a standard player publishing `/clock` from those stamps yields a monotonic logical time;
- no consumer-side affine remap of stamps is required.

## 8.5 Acceptance checks (temporal)

| Check | Severity |
|-------|----------|
| Readable stamps, nonzero | FATAL |
| Per-topic non-decreasing | FATAL |
| Cross-sensor median offset vs declared association (e.g. image vs range) > 50 ms **and** no `max_association_skew_s` in manifest | WARN (FATAL if > 1 s) |
| Storage vs header difference | INFO (latency) |
| Clock reset | FATAL (new); WARN+adapter (legacy) |
| `/clock` present in bag | WARN (ignore on play) |

---

# 9. Sensor measurement semantics

Roles are **semantic**. Topic names are **not** the contract.

### 9.1 Role vocabulary (v1)

| Role | Message type(s) | Typical required profiles |
|------|-----------------|---------------------------|
| `monocular_camera` | `sensor_msgs/msg/Image` | visual |
| `camera_info` | `sensor_msgs/msg/CameraInfo` | visual unless file-only authority |
| `raw_imu` | `sensor_msgs/msg/Imu` | visual-inertial |
| `attitude` | `sensor_msgs/msg/Imu` (`orientation` valid) | attitude-aided visual |
| `downward_range` | `sensor_msgs/msg/Range` | metric monocular with range init |
| `fluid_pressure` | `sensor_msgs/msg/FluidPressure` | baro altitude |
| `relative_altitude` | `mavros_msgs/msg/Altitude` | derived altitude |
| `body_velocity` | `geometry_msgs/msg/TwistWithCovarianceStamped` | velocity-aided |
| `tf_static` | `tf2_msgs/msg/TFMessage` | recommended |
| `ground_truth_odometry` | `nav_msgs/msg/Odometry` | evaluation |

v1 MUST NOT treat `mavros_msgs/Altitude` and `FluidPressure` as the same role.

### 9.2 Monocular image

- **Meaning:** grayscale (SHOULD) or convertible intensity image of a camera.
- **Units:** dimensionless pixel intensities.
- **Encoding:** SHOULD `mono8`. Other encodings MAY; consumer conversion failure is profile incompatibility or WARN.
- **Stamp:** exposure/acquisition, not decode time.
- **`frame_id`:** optical frame.
- **Validity:** finite dimensions; width/height MUST match calibration.

CompressedImage MAY be additional; v1 visual profiles MUST provide raw `Image` or a lossless decode path declared in the manifest.

### 9.3 CameraInfo

- Standard ROS CameraInfo. `K`/`D` vs `P` according to `image_geometry`.
- Stamp SHOULD match the paired image when published per-frame; latched CameraInfo MAY use the first image stamp.

### 9.4 Raw IMU

- `angular_velocity`: rad/s, `imu_frame`.
- `linear_acceleration`: m/s², same frame, including gravity as in ROS IMU convention (as measured).
- `orientation` MAY be unset (`covariance[0] = -1` per sensor_msgs).
- Distinct from `attitude`.

### 9.5 Attitude (AHRS)

- **Meaning:** estimated **orientation** of `orientation_frame` relative to world ENU.
- Quaternion MUST be finite and approximately unit (|‖q‖−1| < 1e-3).
- Gyro/accel fields SHOULD be ignored by attitude-only consumers.
- MUST NOT be SIH/Isaac **truth** unless `role` is clearly evaluation-only (use GT instead).

### 9.6 Downward / beam range

- **Meaning:** scalar distance in meters along the calibrated **axis**, from the calibrated **origin**.
- **Not** automatically geodetic altitude.
- **Not** automatically nadir if the beam is the camera optical axis and the camera is not nadir.
- Invalid samples MUST follow `invalid_policy` (omit preferred).
- `radiation_type` / FOV are informational.

### 9.7 Fluid pressure

- `fluid_pressure`: **pascal**, absolute unless `extensions` says otherwise.
- Stamp: acquisition.
- Conversion to altitude is a **consumer** (or documented producer-derived `relative_altitude` stream). Do not assume ISA in the dataset.

### 9.8 Relative altitude

- `mavros_msgs/Altitude.relative`: meters, producer-defined reference (takeoff latch, Isaac world z, etc.).
- Manifest MUST state `altitude_reference: takeoff | local_origin | unknown` and `positive: up`.
- Mixing Isaac puppet z with barometric relative **without** declaring the source is **FATAL**.

### 9.9 Body velocity

- Linear twist in **body FLU** m/s unless `frame` says otherwise.
- Optional; required only for velocity-aided consumer profiles.

### 9.10 Ground truth

- Pose of `child_frame_id` (SHOULD `base_link`) in `header.frame_id` (SHOULD ENU/world).
- Twist SHOULD be body or declared.
- **MUST NOT** be consumed as a SLAM measurement.
- Optional.

### 9.11 Static TF

- SHOULD include body→optical and body→range if those mounts exist.
- Latched durability.

---

# 10. Capability profiles

Capabilities are **dataset facts**. Consumer profiles are **requirements against those facts**.

### 10.1 Dataset capabilities (vocabulary)

| Capability | Meaning |
|------------|---------|
| `monocular_visual` | At least one `monocular_camera` + calibration |
| `multi_camera` | ≥2 `monocular_camera` ids |
| `attitude` | `attitude` role |
| `raw_imu` | `raw_imu` role |
| `downward_range` | `downward_range` with envelope |
| `relative_altitude` | `relative_altitude` |
| `barometric_pressure` | `fluid_pressure` |
| `body_velocity` | `body_velocity` |
| `ground_truth` | evaluable GT |
| `tf_tree` | consistent static TF or file transforms |

A dataset MUST list every capability it actually supports. Advertising a capability without the streams is **FATAL**.

### 10.2 Consumer views (informative, not in the dataset)

| Consumer view | Needs capabilities |
|---------------|--------------------|
| Attitude-aided metric monocular LocalSLAM (velocity-free) | `monocular_visual` + `attitude` + `downward_range` + (`relative_altitude` **or** `barometric_pressure`) |
| Velocity-aided LocalSLAM | previous + `body_velocity` |
| Visual-inertial (OpenVINS-like) | `monocular_visual` + `raw_imu` |
| Local+Global SLAM | LocalSLAM view; GS consumes estimator outputs, not extra bag sensors |
| Evaluation | `ground_truth` |

Preflight MUST say **`PROFILE_INCOMPATIBLE`** (not dataset FATAL) when the bag is valid but lacks a capability the *operator* requested.

---

# 11. Producer responsibilities

The producer MUST:

1. Publish physically correct SI measurements in declared frames.
2. Stamp `header.stamp` on a single continuous acquisition clock.
3. Apply sensor time offsets **before** recording (not leave PX4/Isaac sawtooth undocumented).
4. Write portable `dataset.yaml`, calibration, and events with **relative** paths.
5. Declare capabilities honestly.
6. Record intended `estimation_start`/`stop` in acquisition time (not wall time).
7. Keep GT out of the measurement contract.
8. Not require the consumer to know PX4, Isaac, or Webots internals.
9. Run producer-side integrity checks (§13) before publishing.

The producer SHOULD:

- Record `tf_static`.
- Include CameraInfo with images.
- Document range axis explicitly.
- Use MCAP.
- Avoid absolute paths in any sidecar.

The producer MAY include extra topics; undeclared extras MUST be ignored by v1 required playback.

---

# 12. Consumer responsibilities

The consumer MUST:

1. Validate the package against this contract before estimating.
2. Select sensor `id`s (especially among multiple cameras).
3. Remap bag topics to **its** subscriptions (never require producers to publish `/EKFslam/image`).
4. Convert calibration into internal parameters (Euler, Kalibr, etc.).
5. Implement lifecycle (`estimation_start`/`stop`) with its own services/threads.
6. Drive playback with standard `ros2 bag play` and `/clock` when using sim time.
7. Record outputs and evaluation **outside** the dataset package (or in a clearly separate run directory).
8. Treat missing capabilities as profile mismatch, not silent substitution (e.g. altitude-as-range fallback is an **estimator option**, not a dataset feature).

The consumer MUST NOT:

- Mutate the published dataset in place as a normal acquisition step.
- Treat the legacy B1 bag as the schema.
- Encode service opcodes into shared dataset files.

---

# 13. Mandatory acceptance checks

Severity:

| Severity | Meaning |
|----------|---------|
| **FATAL** | Package is not contract-compliant. Consumers MUST refuse estimation. |
| **PROFILE_INCOMPATIBLE** | Package is valid; requested consumer view cannot run. |
| **WARN** | Unusual but playable; MUST be reported. |
| **INFO** | Statistics. |

### 13.1 Producer-side (before publish)

- Bag readable; `metadata.yaml` present.
- Manifest schema and relative paths resolve.
- Every `sensors[].topic` exists with declared type.
- Calibration complete for advertised visual/range/IMU mounts.
- Frame names consistent with messages.
- Temporal rules §8.5.
- Events pair and lie in span.
- Rates: SHOULD record median Hz; WARN if camera < 5 Hz for `monocular_visual`.
- Range samples inside envelope or omitted; INFO for in-envelope occupancy.

Asynchronous interleaving of topics is **INFO**, not FATAL.

### 13.2 Consumer-side preflight

All of 13.1 plus:

- Capability vs requested view.
- Distortion model supported by this estimator.
- Exclusive altitude mode vs available roles.
- No remapping of GT into estimator inputs.
- Lifecycle file present if the view needs timed enable.

### 13.3 Directly replayable

PASS iff FATAL=0 and the requested view is not PROFILE_INCOMPATIBLE.

WARN does not block unless the consumer policy says so.

---

# 14. Versioning and extensibility

- `schema_id` uses SemVer after ratification.
- **Major:** breaking field/role/clock meaning.
- **Minor:** additive optional fields, new `x_` events, new roles that v1 ignores.
- **Patch:** editorial.
- v1 consumers MUST ignore `extensions` and unknown optional fields (WARN).
- New roles SHOULD be added in minor versions; unknown roles are WARN, not FATAL, unless listed in `capabilities`.

---

# 15. Complete example of a compliant dataset package

```text
hover_rect_50m_cam480/
  dataset.yaml
  calibration.yaml
  events.yaml
  bag/
    metadata.yaml
    hover_rect_50m_0.mcap
```

`dataset.yaml`:

```yaml
schema_id: ros2-uav-slam-dataset/1.0.0
dataset_id: hover_rect_50m_cam480
title: "Example future recording (not the legacy B1 bag)"
created_utc: "2026-12-04T20:00:00Z"
source: { kind: isaac_sim, system: example_producer, vehicle: iris }
clock:
  name: acquisition
  epoch: arbitrary
  stamp_field: header.stamp
  storage_time: receive_or_record
bag: { path: bag, storage: mcap }
calibration: calibration.yaml
events: events.yaml
frames:
  body: base_link
  world: odom
  convention: { body: flu, world: enu, camera_optical: ros_optical }
capabilities:
  - monocular_visual
  - attitude
  - downward_range
  - relative_altitude
  - ground_truth
  - tf_tree
sensors:
  - id: cam_nadir_480
    role: monocular_camera
    topic: /sensors/cam_nadir/image
    type: sensor_msgs/msg/Image
    frame: cam_nadir_optical
    parent_frame: base_link
    calibration_ref: cam_nadir_480
  - id: cam_nadir_480_info
    role: camera_info
    topic: /sensors/cam_nadir/camera_info
    type: sensor_msgs/msg/CameraInfo
    frame: cam_nadir_optical
    calibration_ref: cam_nadir_480
  - id: ahrs
    role: attitude
    topic: /sensors/ahrs/imu
    type: sensor_msgs/msg/Imu
    frame: base_link
    calibration_ref: ahrs
  - id: beam_range
    role: downward_range
    topic: /sensors/range
    type: sensor_msgs/msg/Range
    frame: cam_nadir_optical
    calibration_ref: beam_range
  - id: alt_rel
    role: relative_altitude
    topic: /sensors/altitude
    type: mavros_msgs/msg/Altitude
    frame: base_link
  - id: gt
    role: ground_truth_odometry
    topic: /eval/truth/odom
    type: nav_msgs/msg/Odometry
    frame: odom
  - id: tf0
    role: tf_static
    topic: /tf_static
    type: tf2_msgs/msg/TFMessage
    frame: base_link
ground_truth: { sensor_id: gt }
```

`calibration.yaml` (abbreviated):

```yaml
schema_id: ros2-uav-slam-calibration/1.0.0
body_frame: base_link
tf_authority: file
sensors:
  cam_nadir_480:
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
    T_parent_optical:
      translation_m: [0.0, 0.0, -0.048]
      rotation_xyzw: [0.70710678, -0.70710678, 0.0, 0.0]  # example; MUST be the true mount
    intrinsics_in_bag: true
  beam_range:
    quantity: slant_range
    frame: cam_nadir_optical
    origin_in_parent: [0.0, 0.0, -0.048]
    axis_in_sensor: [0.0, 0.0, 1.0]
    min_range_m: 0.1
    max_range_m: 150.0
    invalid_policy: omit
  ahrs:
    imu_frame: base_link
    orientation_frame: base_link
    orientation_convention: enu_flu
    quantity: ahrs_orientation
```

`events.yaml`:

```yaml
schema_id: ros2-uav-slam-events/1.0.0
clock_domain: acquisition
time_unit: s
events:
  - time_s: 96.660288000
    type: hover_established
  - time_s: 96.660288000
    type: estimation_start
    interval_id: "0"
  - time_s: 307.684317000
    type: estimation_stop
    interval_id: "0"
```

Topic names in this example are **illustrative**. They MUST NOT be copied as a requirement.

Consumer conversion (LocalSLAM) of `T_parent_optical` into `Mono_cam_2_robot_*` is **out of band** and MUST use a verified round-trip to the estimator’s rotation convention (REPLAY-B1c.2: Euler yaw sign is estimator-specific).

---

# 16. Current implementation compatibility assessment

## 16.1 UAV Accelerator acquisition (committed `9f2f3329`)

**Already useful / partially aligned**

- Standard ROS types on `/slam/*` (`Image`, `CameraInfo`, `Imu`, `Range`, `Altitude`, `Odometry`, `TFMessage`).
- Explicit camera YAML (K, D, 3×3 mount, optical frame).
- Range YAML: meters, min/max, optical-axis slant, `camera_optical`.
- IMU FRD→FLU conversion on the shim.
- Intent of `start_slam` / `stop_slam` in flight plans.
- MCAP recording of `/slam/**` + `/tf_static`.
- Producer preflight (`recording_check.py`) for rates/gaps.
- `Px4Clock` / `ClockFit` as *attempts* at a continuous acquisition clock.

**Gaps vs this contract**

- No portable `dataset.yaml`; run directories use absolute host paths in replay configs.
- `flight_events.csv` is PX4-µs + truth-stamp + stringly `start_slam: no-op`, not `estimation_start`.
- Topic names `/slam/...` are de facto schema.
- Dual cameras share a mount but calibration is split across Isaac params + relay YAML + estimator YAML.
- `header.stamp` on SIH can still be timesync-hostile; README documents 0.3 s jumps — **non-compliant** as a *future* dataset until fully removed at record time.
- Isaac `relative` altitude and PX4 baro are different physical quantities on different topics; easy to mis-declare.
- Range is camera-axis slant, while LocalSLAM *interprets* a “downward” association — physically OK if declared; currently implicit.
- Lifecycle services are not in the bag (correct); sidecar is not contract-shaped.
- OpenVINS serial replay bypasses `ros2 bag play` (consumer choice; not a dataset defect).

## 16.2 VSLAM-drone consumption (committed LocalSLAM + working-tree replay)

**Aligned ideas (ADR standalone replay)**

- `ros2 bag play` + `/clock` + remaps.
- Estimator source-agnostic subscriptions (`Sensor_input_mode: standard`).
- GT must not enter the EKF.

**Divergences**

- Working-tree `rosbag-dataset-contract.md` is **LocalSLAM-profile-centric** (topic map into `/EKFslam/*`, `Mono_cam_*` in the dataset). That is a **consumer adapter spec**, not this contract.
- Prepare-dataset **copies storage timestamps from headers** — legacy repair for mixed domains; **MUST stay an adapter**.
- Nested combined `quad_params` YAML and Euler extrinsics are consumer/estimator files.
- Recorded lifecycle currently parses UAV `flight_events.csv` (adapter).
- Distortion: production LocalSLAM uses k1,k2 plumb_bob — profile limit, not dataset limit.

## 16.3 Mechanisms that MUST remain adapters

| Mechanism | Why adapter |
|-----------|-------------|
| B1c prepared bag | Timestamp rewrite; subset topics; not a native package |
| `flight_events.csv` parser | UAV-specific columns |
| `Mono_cam_2_robot_*` in a “manifest” | Estimator Euler, including −π/2 vs +π/2 pitfall |
| Unwrap `/lslam` under `/EKFslam` | Bringup YAML packaging, not data |
| Altitude-as-range fallback | Estimator policy |
| `ekf_run_service` `'v'` | Estimator opcode |
| Absolute `recorded_events_file` paths in replay YAML | Packaging violation |

---

# 17. Acquisition-side migration checklist

When implementation is authorized, UAV Accelerator SHOULD:

1. Emit a dataset **directory** with `dataset.yaml` + relative `bag/`.
2. Write `events.yaml` with `estimation_start`/`stop` copied from plan marks in **acquisition** time (the same domain as `/slam/*/header.stamp`), not PX4 µs as the primary field.
3. Keep `flight_events.csv` as an optional export for existing eval scripts.
4. Export `calibration.yaml` from camera/range/IMU YAML + TF (ROS quaternion), not estimator Euler.
5. Declare `capabilities` and sensor `id`s for camera vs camera2.
6. Set `clock.storage_time: receive_or_record` and **stop requiring** stamp==storage for new bags.
7. Guarantee continuous stamps at the relay (timesync compensation on **all** advertised streams).
8. Declare range `quantity: slant_range` and axis in `camera_optical`.
9. Declare altitude source (`isaac_world_z` vs `px4_baro_relative`) in the altitude sensor block.
10. Label `/slam/imu` as `raw_imu` and `/slam/attitude` as `attitude` separately.
11. Never record `/clock` as a required topic.
12. Pass producer validator §13.1 in CI on sample recordings.

---

# 18. Replay-side migration checklist

When implementation is authorized, VSLAM-drone SHOULD:

1. Prefer `dataset.yaml` over ad-hoc replay YAML topic maps; generate remaps from `sensors[]`.
2. Keep operator YAML only for domain, rate, viewer, estimator YAML **path**, selected sensor `id`.
3. Convert `T_parent_optical` → internal Euler with tests (do not store Euler in the dataset).
4. Map `estimation_start`/`stop` to LocalSLAM reset/enable/disable; do not write services into the dataset.
5. Retain `prepare_dataset` **only** behind `legacy_adapter: uav_b1_2026`.
6. Report PROFILE_INCOMPATIBLE vs FATAL as in §13.
7. Continue `ros2 bag play` as the only required player for contract datasets.
8. Isolate process/domain concerns in the tool; they are **not** dataset requirements.

---

# 19. Legacy test-bag compatibility strategy

The prepared UAV B1c bag and `flight_events.csv` remain valid **inputs to an adapter**:

```text
legacy recording/
  bag/
  flight_events.csv
  (camera yaml in the UAV repo, not in the bag)
        │
        ▼  adapter (consumer-side, explicit)
contract-shaped view (ephemeral or written to a derived package)
  dataset.yaml     # generated
  calibration.yaml # from B1c.2 verified mount + CameraInfo
  events.yaml      # start_slam → estimation_start
  bag/             # original or prepared; preparation flagged legacy
```

Rules:

- The adapter MAY rewrite storage timestamps for **that** bag only.
- The adapter MUST tag `source.kind` and `extensions.legacy_adapter`.
- Validators MUST treat adapter output as **legacy**, not as proof that stamp rewrite is part of v1 acquisition.
- Topic names `/slam/camera2/...` MAY appear in the generated manifest as *this recording’s* names.
- Do not change the historical bag in place as the global contract.

---

# 20. Open architectural decisions requiring review

1. **Events file format:** YAML (recommended) vs CSV-primary with YAML compile step for onboard writers.
2. **Optional `/dataset/events` topic** and whether a shared message type should live in `interfaces`.
3. **`tf_authority` default** when both file and bag exist (`file` recommended).
4. **CameraInfo-only vs file-only:** allow visual datasets with *only* bag CameraInfo and transforms in `tf_static` (no `calibration.yaml`)? This draft currently requires a calibration file whenever visual is advertised, to keep mounts explicit.
5. **Compressed images** as a first-class visual capability in v1.1.
6. **Stereo / GNSS / magnetometer** roles — defer to v1.1 vocabulary.
7. **Whether `relative_altitude` from Isaac world z may share the `mavros_msgs/Altitude` type** (convenient, physically overloaded). Alternative: require `nav_msgs/Odometry` z-only or a documented `extensions.altitude_quantity`.
8. **Maximum allowed undocumented cross-sensor skew** (draft: WARN 50 ms, FATAL 1 s).
9. **Schema ratification name** (`ros2-uav-slam-dataset/1.0.0` vs a joint repo path).
10. **Shared ownership** of the ratified document (which git repo is canonical).

---

## Appendix A — Mapping from current LocalSLAM-centric contract

Working-tree `docs/contracts/rosbag-dataset-contract.md` remains useful as a **consumer preflight checklist** for today’s estimator. After ratification it SHOULD be rewritten as “LocalSLAM consumer profile against `ros2-uav-slam-dataset`” rather than as the shared dataset law.

## Appendix B — Physical pitfalls already observed (requirements, not schema)

| Pitfall | Contract implication |
|---------|----------------------|
| Euler +π/2 vs −π/2 for the same optical mount | Dataset stores quaternions/matrices; Euler is consumer-only |
| Two resolutions, one mount | Two sensor ids, shared `T_parent_optical` |
| Range ~49 m vs 6 m sonar defaults | Envelope is **dataset calibration**, not estimator folklore |
| Nested bringup YAML | Not a dataset object |
| `start_slam` as no-op in `estimator=none` bags | Events are intent, independent of whether an estimator ran live |
| Storage vs header mismatch | Allowed; do not normalize as acquisition policy |

---

*End of draft. Implementation is not authorized by this document.*
