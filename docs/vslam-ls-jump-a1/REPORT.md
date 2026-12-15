# LS-JUMP-A1 · Position discontinuities at yaw branch cuts

## Four-event audit

The original FW-A6-FINAL estimates jumped at the two ENU yaw branch cuts on each payload, with smooth native aircraft and payload movement. Positions and Euler angles below use the native tick nearest each reported odometry step. The exact baseline camera, AHRS, laser, sensor pose and estimator events for each ±2 s window are retained in `.ls-jump-a1-data/event-neighborhoods.json`.

| Run, lap | Odometry jump / physical yaw crossing | Segment | Aircraft ENU XYZ (m) | Payload AHRS ENU XYZ (m) | Payload roll / pitch / yaw (°) | Estimated / true step |
|---|---|---|---|---|---|---|
| Rigid 1 | 31.619 / 31.608 s | Arc 3 | 117.872, 128.964, 80.341 | 117.847, 129.094, 79.777 | −12.94 / −2.47 / −179.90 | 45.65 / 0.382 m |
| Stabilized 1 | 31.611 / 31.608 s | Arc 3 | 117.965, 128.943, 80.342 | 117.944, 129.054, 79.775 | +0.69 / −0.10 / −179.94 | 35.84 / 0.382 m |
| Rigid 2 | 110.667 / 110.624 s | Straight 4 | 102.639, 131.619, 80.667 | 102.606, 131.783, 80.112 | −16.47 / −3.19 / −179.53 | 59.89 / 0.390 m |
| Stabilized 2 | 110.675 / 110.632 s | Straight 4 | 102.544, 131.640, 80.672 | 102.516, 131.782, 80.113 | −0.45 / −0.12 / −179.46 | 65.68 / 0.390 m |

Unwrapped physical heading progressed continuously through roughly 180° and 540°. The first event occurred inside the arc. The second followed the arc-to-straight transition. The actual quaternion sign flipped at 31.640/110.664 s rigid and 31.608/110.632 s stabilized. In particular, the first rigid estimator step preceded the quaternion sign flip. The physically equivalent quaternion signs produce the same rotation and AHRS observation. Four principal-yaw zero crossings on each bag, around 12.65, 87.55, 89.95 and 90.82 s, had no corresponding major jump. All four principal ±π crossings in the original matched runs coincided with reported jumps. The source data includes the camera and AHRS acquisition stamps, laser ranges, estimated positions and body velocities, landmarks and available feature packets. The original odometry observer did not record estimator Euler state, so direct before/after state attitude is available for the traced operation below.

## Production attitude path

1. `Imu_std_callback` calls `imu_to_internal_att`. The converter rejects unavailable orientation, nonfinite or degenerate quaternions and norm errors beyond 10⁻³. It forms a tf2 rotation matrix and extracts principal RPY. The matrix construction is scale-invariant for a usable quaternion and invariant to the overall sign. The internal basis maps these Euler values as (roll, −pitch, −yaw), and preserves the acquisition stamp. The supported RPY chart has principal roll and yaw around [−π, π] and pitch around [−π/2, π/2].
2. `enqueue_observation` records historical attitude before the enable gate. The history helper unwraps yaw and roll for the causal regression and rewraps its initial result. C1 Modes 1 and 2 seed absolute internal attitude at the initialization epoch. Mode 0 retains its historical `yaw_at_home` relative convention and home wrapping.
3. Pending timestamp slots select live attitude observations. The estimation cycle propagates to their acquisition time and dispatches the production Euler attitude update in `EKF::ekf_step`. The noise-driven Euler predictor integrates angle state continuously, and uses trigonometric transforms for position propagation. It may therefore hold a yaw outside the principal interval. The alternate quaternion-specific attitude function has no caller on this production path.
4. In the original Euler update, `AngleWrap` adjusted the measurement yaw by one approximate 2π period, and the predicted yaw remained continuous. The Kalman update multiplied the direct subtraction `z−h` by the full gain, so attitude–position and attitude–velocity cross-covariances affected translation. A principal measurement near +π minus a predicted yaw near −π produced an innovation near +2π. Normalizing only the measurement could not make that difference continuous.
5. The fix takes the shortest periodic residual for roll and yaw with `std::remainder` and an exact 2π period before multiplying by the unchanged Kalman gain. Pitch still uses the difference in the existing bounded Euler chart. The state itself remains continuous, with no new state wrapping, position clipping or covariance adjustment. Existing public odometry converts the Euler state to a canonical-sign quaternion with the established basis mapping and keeps the published position tied to the corrected EKF state.

## Causal replay evidence

The first stabilized bag was replayed to 34 s with the pre-correction build and existing dynamic diagnostics. The resolved XY cutoff and sensor configuration were the same as FW-A6-FINAL. Replay scheduling changed the jump magnitude from the original but retained the same acquisition boundary and region. At AHRS acquisition 31.608 s, the predicted internal yaw was −3.13953 rad and the raw yaw innovation was +6.28010 rad. The **AHRS update itself** moved the state by (+9.371, −24.468, +0.158) m internally, a 26.202 m position correction, and changed its body velocity by (−1.370, −0.166, +0.146) m/s. The following visual update at 31.616 s corrected position by about 0.028 m. The position discontinuity was already present in the EKF state before odometry conversion. Prediction, visual and map operations were not the source of that traced discontinuity.

On the corrected stabilized replay at the same acquisition stamp, the logged raw yaw residual was +6.28008 rad, the actual used residual was −0.003110 rad, and the position correction was 0.0320 m. Applying the corrected replay's same gain block to its raw residual as a diagnostic counterfactual gives 65.11 m. That counterfactual uses the corrected run's gain and does not estimate the original run's gain. The production update is unchanged apart from its residual representation.

Opt-in dynamic diagnostics retain before/after state and per-operation deltas. The narrow additional attitude CSV records the measurement and state timestamps, measured and predicted RPY, raw and used residuals, position/velocity correction and the corresponding gain blocks. Original full-flight logs do not contain per-operation EKF traces. The pre-correction maximum attitude innovation and correction below therefore apply to the focused replay. [Pre-correction Plot2 around 34 s](baseline-jump.png)

## Before and after

**Outcome A.** The focused pre-correction replay localized the discontinuity to the Euler AHRS update, and the shortest-residual correction removed the large steps in both full preserved bags. All comparisons use each payload's own registered truth and matched times, with no fitted rotation or scale. The common original/corrected support ends at 155.987 s rigid and 155.995 s stabilized. Autonomous relative metrics are referenced to the production 7.000 s cutoff.

| Measure | Rigid original → corrected | Stabilized original → corrected |
|---|---:|---:|
| Largest consecutive estimated position step | 59.892 → 3.536 m | 65.682 → 3.394 m |
| Largest-step timestamps and true displacement | 110.667 s, 0.390 m → 4.235 s, 3.445 m | 110.675 s, 0.390 m → 4.227 s, 3.308 m |
| Maximum corrected step near original event, lap 1 / lap 2 | 0.468 / 0.424 m | 0.461 / 0.632 m |
| Steps ≥5 m | 3 → 0 | 3 → 0 |
| Horizontal RMSE | 50.65 → 10.34 m | 57.49 → 1.85 m |
| Vertical RMSE | 7.14 → 10.17 m | 1.37 → 1.02 m |
| 3D RMSE | 51.15 → 14.50 m | 57.50 → 2.12 m |
| Absolute terminal error | 84.05 → 22.78 m | 94.32 → 2.73 m |
| Autonomous relative displacement RMSE | 51.56 → 14.36 m | 58.06 → 2.22 m |
| Normalized autonomous endpoint drift | 4.08% → 1.09% | 4.58% → 0.14% |
| Accepted visual updates | 3,957 → 3,784 | 4,039 → 4,089 |
| Longest gap between matched track packets | 0.160 → 0.224 s | 0.224 → 0.224 s |

The largest corrected steps occurred across early odometry intervals of 0.200 s rigid and 0.192 s stabilized. Their magnitudes are close to the actual travel during those intervals. The three original large steps per bag include a smaller follow-on step near the second event. The 5 m cutoff is only for reporting the step count. Both corrected runs fused 28 Mode 2 XY observations, last fused at 6.904 s, preserved the 7.000 s cutoff, and retained a single reference epoch. Handover was logged at 7.027 s rigid and 7.011 s stabilized. No non-finite pose or unexpected reset was observed.

The focused pre-correction trace reached 6.28010 rad raw attitude innovation and 26.202 m AHRS position correction. Over the corrected full records, maximum raw innovation norm reached 12.568 rad rigid and 12.568 rad stabilized, as expected from continuous predicted yaw over two revolutions. The actual used norms peaked at 0.01158 and 0.01165 rad, and the largest logged AHRS position corrections were 0.178 and 0.187 m. These are the actual gain-applied corrections, with no correction clipping. The rigid vertical RMSE increased and a 22.78 m terminal error remains. Correcting the yaw boundary addresses discontinuities without establishing a general drift bound.

[Four position-error windows](jump-windows.svg) · [Native yaw histories](attitude-boundaries.svg) · [Machine-readable comparison and baseline operation records](validation.json)

## Regression, Plot2 and reproduction

Ten focused LocalSLAM suites passed after rebuilding the production component. The added tests exercise the real Euler update through `ekf_step`, with nonzero attitude–position covariance, positive and negative crossings of ±π and 0/2π, repeated rotations, and a roll boundary. A converter test confirms identical attitude from equivalent quaternion signs. Existing initialization, handover, sensor, odometry, camera and range suites passed.

The preserved straight-cruise bag retained its production 3.000 s Mode 2 handover. Over the common 3.035–52.523 s window, 3D RMSE was 0.439 m before and 0.375 m after, terminal error was 0.516 m before and 0.472 m after, and the accepted visual update counts were 1,261 and 1,230. The largest corrected step matched the 2.640 m of true travel over its 0.176 s interval.

- Original evidence. [Focused failure replay near 34 s](baseline-jump.png) · [Original rigid terminal](../vslam-fw-a6-final/rigid-terminal.png) · [Original stabilized terminal](../vslam-fw-a6-final/stabilized-terminal.png)
- Corrected rigid. [After first crossing, 46.592 s](rigid-32s.png) · [Second crossing window, 111.016 s](rigid-111s.png) · [Terminal](rigid-corrected.png)
- Corrected stabilized. [First crossing window, 32.080 s](stabilized-32s.png) · [Second crossing window, 111.136 s](stabilized-111s.png) · [Terminal](stabilized-corrected.png)

The [replay guide](GUIDE.md) gives executable commands with `HOLD_PLOT`. Persistent event traces, state and innovation CSVs, complete timestamp-matched error histories and ±2 s native/estimator records are under `.ls-jump-a1-data/`. The cruise process inherited the stabilized diagnostic path. The two state traces are available individually as `stabilized-flight-state.csv` and `cruise-state.csv`. The analysis uses the preserved `stabilized-flight-attitude.csv`, copied before the cruise process reused the path. The cruise innovation trace is available as `cruise-attitude.csv`. The original MCAP bags and reports remain at their recorded locations.

The production change is confined to `src/localslam/src/ekf_attitude_update.cpp`. Tests extend `src/localslam/test/test_init_mode_c1_a2.cpp` and `src/localslam/test/test_sensor_conversions.cpp`. The other changes are the data-directory ignore entry, this record, replay and analysis scripts, guide, diagnostics, and screenshots. No new Webots flights were required.
