# LocalSLAM production timing

**Status:** production default (TIME-D1)  
**Estimator:** timestamp-driven regular EKF cycle (`Prediction_model: noise_driven`)

## Supported configuration

| Parameter | Production value | Role |
|-----------|------------------|------|
| `Prediction_model` | `noise_driven` (UAV) | Process model; timestamp-driven cycle only |
| `Max_freq_output` | `33` | Regular-cycle and odometry publish cap |
| `Attitude_meas_min_interval_ms` | `20.0` | Intentional attitude selection |
| `Pred_dt_max` | `0.05` | Numerical integration substep |
| `Pred_meas_max_gap_s` | `60.0` | Reject unsupported elapsed physical Δt (not a step cap) |

Wall-clock noise-driven prediction is **retired**. UAV hardware, Webots, and
standard `ros2 bag play` share the timestamp-driven cycle.

### Other prediction models (not removed)

`differential_robot` and `odometry_vw_robot` remain in the tree and still run
on the legacy odometry worker. Quaternion noise-driven prediction is kept
but unused. All of these are marked **needs timing-architecture update**.
YAML: `config/mobile_params.yaml`, `config/omni_params.yaml`. Init logs a
warning.

## Retired keys (removed)

Do not put these on production nodes. They are no longer declared:

`Prediction_time_source`, `Measurement_ingress_mode`, `Prediction_only_enable`,
`Meas_reorder_window_ms`, `Meas_ordered_buffer_capacity`.

TIME-* overlays under `config/lslam_time_*.yaml` are **historical artifacts**
and are not required to load on current production LocalSLAM.

## Logical clock

The worker uses the node ROS clock (`RCL_ROS_TIME`). With `use_sim_time:=true`,
cycles wait until ROS time is active (`/clock`). Hardware uses the same clock
type with simulation time off. Backward logical time is not integrated.
Unsupported forward gaps abort the cycle without clamping.

## Execution (noise_driven)

```
if !enabled: poll 1 ms
if !initialized: take earliest attitude → system_init → latch t_state
else:
  logical = ROS clock (RCL_ROS_TIME)
  if logical − t_state < 1/Max_freq_output: yield (CPU poll)
  else:
    if dt_avail > Pred_meas_max_gap_s: abort (no clamp)
    cycle_end = logical
    for each pending modality (≤1, oldest first, acq ≤ cycle_end):
      propagate t_state → t_meas if needed
      ekf_step(meas)          # equal-time correction; visual sync
    propagate t_state → cycle_end   # Pred_dt_max substeps only
    if cycle completed: publish odom/path (throttle) + KF/landmarks on frames
  apply queued GlobalSLAM pose delta (serialized on this worker)
```

Enabled-worker **continuous polling with `yield`** is a known CPU cost (deferred
optimization). Do not accumulate measurements while disabled.

## Computational parallelism (COMPUTE-B1)

| Layer | Production behavior |
|-------|---------------------|
| Armadillo OpenMP | **Off** (no `-fopenmp` in LocalSLAM build) |
| BLAS / LAPACK | Reference implementation, **single-threaded** |
| OpenCV | `OpenCV_num_threads: 1` → `cv::setNumThreads` once at EKFslam init |

`OpenCV_num_threads: 0` restores the OpenCV default pool (hardware concurrency).
Values `> 1` are supported for future on-target experiments. This setting is
**process-wide**: in `component_container` it applies to every OpenCV user in that
process (LocalSLAM visual pipeline, and Plot2 / control if co-loaded).
It does **not** set CPU affinity.

COMPUTE-A2 (rect100, Plot2 on) showed **no meaningful CPU or RTF penalty** when
restricting OpenCV to one thread vs the default pool; container CPU was not
reduced. Promotion favors predictable footprint for embedded UAV targets.
Evidence: `docs/evidence/lslam_compute_a2/`.

## GlobalSLAM

Keyframe stamps, EstimatorReference, and correction handshake are unchanged.
TIME-C3 validated mapping and visual loop **commit** with Local feedback OFF.
Runtime validation of Local pose writeback under this cycle is still outside
the accepted matrix.

Historical evidence: `docs/evidence/lslam_time_*/` (do not rewrite).
ADR: `docs/adr/localslam-timestamp-driven-estimator.md`.
