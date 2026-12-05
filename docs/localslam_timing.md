# LocalSLAM production timing

**Status:** production default (**TIME-E5**, 2026-12-05)
**Estimator:** timestamp-driven regular EKF cycle (`Prediction_model: noise_driven`)

---

## Production timing parameters (UAV noise_driven)

Validated on native UAV Accelerator replay (**TIME-E3**) and Webots D3 mission with GlobalSLAM (**TIME-E4**). Evidence: `docs/evidence/lslam_time_e3/`, `docs/evidence/lslam_time_e4/`, consolidation **`docs/evidence/lslam_time_e5/`**.

| Parameter | Production value | Role |
|-----------|------------------|------|
| `Prediction_model` | `noise_driven` (UAV) | Process model; timestamp-driven cycle only |
| `Estimation_delay_s` | **`0.125`** | Horizon lag behind logical ROS time (**`0.0`** = zero-delay, supported) |
| `Attitude_meas_min_interval_ms` | **`33.333`** | Admit-side attitude decimation (~30 Hz selection) |
| `Max_freq_output` | `33` | Regular-cycle eligibility and odometry publish cap |
| `Pred_dt_max` | `0.05` | Numerical integration substep |
| `Pred_meas_max_gap_s` | `60.0` | Reject unsupported elapsed physical Δt (not a step cap) |

**Delayed horizon:** \(t_\mathrm{horizon} = t_\mathrm{logical} - \texttt{Estimation\_delay\_s}\). The 125 ms default is the validated initial production value for this stack; it is not claimed optimal for every sensor platform.

**Bounded retention** (fixed capacities): attitude **8**, camera frame **4**, downward range **4**, altitude **4**; other modalities capacity **1** (latest-value overwrite).

Historical TIME-E3 overlay file `src/localslam/config/localslam_time_e3_experimental.yaml` matches these keys and remains for reproducing archived E3/E4 effective YAML merges only.

---

## Time semantics

| Time | Meaning |
|------|---------|
| **Logical** | Node ROS clock (`RCL_ROS_TIME`) — when the worker wakes |
| **Acquisition** | Physical measurement timestamp on each sample (`t_acq`) |
| **Authoritative state** | Filter state time `t_state` after a completed regular cycle |
| **Horizon** | `t_logical − Estimation_delay_s` — end of the integration window |

**Outputs (Strategy 1):** regular odometry/path use **`header.stamp = t_state`**, not logical time. Intentional control-side latency when `Estimation_delay_s > 0`. Keyframe and visual-side stamps keep acquisition-time semantics where defined (D2a independence from odometry throttle).

---

## Execution path (noise_driven)

```
ROS measurement callback
  → validate t_acq
  → modality admission (attitude min-interval at admit)
  → bounded retention (mutex_dat; short critical section)

EKF worker (single thread)
  → read t_logical
  → t_horizon = t_logical − Estimation_delay_s
  → if !initialized: earliest eligible attitude with t_acq ≤ t_horizon → init
  → if t_horizon < t_state: poll (no backward propagation)
  → if t_horizon − t_state < 1/Max_freq_output: poll
  → if gap > Pred_meas_max_gap_s: abort cycle
  → lock mutex_dat → latest eligible per modality in [t_state, t_horizon]
      → discard unselected eligible; retain t_acq > t_horizon → unlock
  → for selected (chronological t_acq): range/frame association, predict to t_acq, ekf_step
  → predict tail to t_horizon
  → publish odom/path (throttled) if cycle completed with positive-time propagation
```

**Invariants:** one EKF state; synchronous visual in worker; ≤1 correction per modality per cycle; equal-timestamp corrections without artificial propagation; overflow drops **furthest-future** sample; measurements admitted during EKF work apply to **later** cycles only.

Enabled-worker **continuous polling with `yield`** remains a known CPU cost. Do not buffer measurements while the estimator worker is disabled.

**Unmigrated models:** `differential_robot` and `odometry_vw_robot` use the legacy odometry worker (`config/mobile_params.yaml`, `config/omni_params.yaml`). Quaternion noise-driven prediction is unused.

---

## Retired keys

Do not use on production nodes (not declared):

`Prediction_time_source`, `Measurement_ingress_mode`, `Prediction_only_enable`,
`Meas_reorder_window_ms`, `Meas_ordered_buffer_capacity`.

`config/lslam_time_*.yaml` overlays are **historical** experiment artifacts.

---

## Configuration precedence

1. Node parameter declarations in `parameters.cpp` (fallback if YAML missing a key).
2. Launch `--params-file` (quad / mission YAML under `/lslam/ros__parameters`).
3. Package install default `src/localslam/config/localslam_params.yaml`.
4. Optional replay `localslam_params_overlay` (historical pin only since TIME-E5).

Audit mission YAML and launch wrappers for stale `Attitude_meas_min_interval_ms: 20.0` or missing `Estimation_delay_s` when expecting pre-E5 behavior — use explicit `Estimation_delay_s: 0.0` for zero-delay.

---

## Diagnostics

Opt-in via `Time_diag_enable` / `LSLAM_TIME_DIAG`. Field names are stable for analysis tools (`meas_b3_*`, `temporal_e2`, buffer depths, state lag vs logical and vs horizon). Overflow counters count **furthest-future evictions** at admit, not late rejections after the horizon.

---

## GlobalSLAM and remaining limitations

GlobalSLAM interfaces unchanged. **Local pose writeback under the delayed horizon is not validated.** Native dataset GT frame mismatch can inflate raw ATE. Replay stop/truncation and scheduler lifecycle gaps from E3 remain documented in evidence reports. Do not treat these as resolved in E5.

ADR: `docs/adr/localslam-timestamp-driven-estimator.md` (§21–§22).