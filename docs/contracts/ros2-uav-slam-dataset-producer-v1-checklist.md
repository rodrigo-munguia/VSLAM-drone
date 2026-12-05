# UAV SLAM dataset producer checklist (contract v1.0)

**Normative spec:** [`ros2-uav-slam-dataset-contract-v1.md`](ros2-uav-slam-dataset-contract-v1.md)  
**Audience:** UAV Accelerator and other acquisition systems.  
**Status:** Matches v1.0 pending human approval. Not an authorization to implement.

Use this list when cutting a **native v1** package. Do not use it to justify stamp-rewrite of the legacy B1 bag.

---

## Package

- [ ] Directory named `dataset_id` (`[a-z0-9][a-z0-9._-]*`).
- [ ] `dataset.yaml`, `bag/` (rosbag2 + `metadata.yaml`), `calibration.yaml`.
- [ ] `events.yaml` if any `estimation_start` / `estimation_stop`.
- [ ] All sidecar paths **relative**; no host-absolute paths.
- [ ] `bag.storage: mcap` (preferred) or `sqlite3`.
- [ ] No requirement to record `/clock`, estimator outputs, or services.

## Manifest

- [ ] `schema_id: ros2-uav-slam-dataset/1.0.0`.
- [ ] `source.kind` truthful (`hardware` only for real sensors).
- [ ] `recording.class`: `complete_flight` | `excerpt` | `other`.
- [ ] If `complete_flight`: recorder running **before takeoff** through **landing**; not started at SLAM enable.
- [ ] `frames.convention.body: flu`, `world: enu`, `camera_optical: ros_optical`.
- [ ] Every advertised stream is a `sensors[]` row: `id`, `role`, `topic`, `type`, `frame`.
- [ ] Multiple cameras: distinct `id`s; consumer selects by `id`.
- [ ] `camera_info.pair` (or shared `calibration_ref`) matches the image `id`.
- [ ] `relative_altitude` includes `altitude.{quantity,source,reference,positive,field}`.
- [ ] `capabilities` lists every supported capability; no capability without streams.
- [ ] Extra bag topics left undeclared (allowed).
- [ ] `ground_truth.sensor_id` if GT is advertised; GT not a SLAM measurement.

## Clocks (Jazzy)

- [ ] `header.stamp` = acquisition time, one epoch/scale for all sensors.
- [ ] Hardware/sim time offsets applied **before** recording (no undocumented 0.3 s timesync sawtooth).
- [ ] Bag `recv_timestamp` is the playback/`/clock` timeline — **not** assumed equal to `header.stamp`.
- [ ] `clock.bag_storage.relation_to_acquisition: transport_delay` (or `copied_from_header`).
- [ ] Median `(recv − header)` in **[−0.05, 2.0] s** on advertised non-TF topics (else not v1).
- [ ] No clock reset (backward `header.stamp` &gt; 1 s on a topic).
- [ ] Isolated &lt;50 ms reorder: acceptable (WARN); do not “fix” by rewriting the bag as policy.
- [ ] `tf_static` stamps MAY be zero.
- [ ] `events.yaml` `time_ns` on the **same** acquisition clock as `header.stamp`.

## Calibration

- [ ] `schema_id: ros2-uav-slam-calibration/1.0.0`.
- [ ] `tf_authority` and `intrinsics_authority` declared (`file` | `bag` | `both` / `camera_info`).
- [ ] If `both`, file vs bag TF/CameraInfo agree.
- [ ] `T_parent_child`: \(p_{parent} = R_{parent\leftarrow child}\,p_{child} + t_{parent\leftarrow child}\); quaternion **xyzw** of \(R\); \(t\) = child origin in parent (metres).
- [ ] No LocalSLAM Euler (`Mono_cam_2_robot_*`) in the dataset.
- [ ] Raw images: `image_geometry: raw`, \(K\) + \(D\); rectified: \(D=0\), \(P\) matches `fx,fy,cx,cy`.
- [ ] Two resolutions, one mount: **identical** `T_parent_child`, distinct K/size/CameraInfo.

## Range

- [ ] `quantity: slant_range`.
- [ ] `T_parent_child` of the range frame + `axis_in_sensor` (optical +z if boresight).
- [ ] If co-located with a camera, \(T\) matches that camera.
- [ ] Message `min_range`/`max_range` agree with calibration.
- [ ] ROS validity: discard `range < min_range` or `range > max_range`; do **not** ship LocalSLAM exclusive gates as dataset rules.
- [ ] Prefer `invalid_policy: omit` for invalid samples.

## Altitude / IMU / attitude

- [ ] `raw_imu` and `attitude` are separate roles/topics if both exist.
- [ ] AHRS is not truth; truth is `ground_truth_odometry`.
- [ ] Altitude `source` is explicit (`isaac_world_z` vs `baro_mavros_relative` vs `other`).

## Events

- [ ] `schema_id: ros2-uav-slam-events/1.0.0`, `clock_domain: acquisition`.
- [ ] Integer `time_ns` only (no `time_s`).
- [ ] Paired non-overlapping `estimation_start` / `estimation_stop` with integer `interval_id`.
- [ ] Sorted by `time_ns`, then type rank (hover before `estimation_start` at equal time).
- [ ] No service names or opcodes.
- [ ] Complete-flight + hover-then-SLAM mission: `hover_established` at or before `estimation_start`; recorder already running.

## Checks before publish

- [ ] Bag readable; every declared topic/type present.
- [ ] Stamp/clock rules pass.
- [ ] Intervals inside acquisition span (±1 ms).
- [ ] `complete_flight` span covers takeoff through landing.
- [ ] Do **not** treat async multi-topic delivery as a defect.

## Legacy recordings

- [ ] Do not present stamp-rewritten B1/B1c bags as native v1 acquisition.
- [ ] If wrapping: `extensions.legacy_adapter` and a derived package.
