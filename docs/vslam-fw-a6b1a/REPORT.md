# FW-A6b.1a · Seven-second Mode 2 initialization

**Outcome A.** On the same 790 m fixed-wing recording, Mode 2 fused 68 synthetic XY observations and handed over at estimator state time 10.011 s. It started with zero estimated forward speed, as Mode 1 did, and first reached 14 m/s forward at 5.115 s versus 8.715 s for Mode 1. It ended 0.013 m ahead along track, compared with 17.874 m behind for Mode 1. This was an experiment with ideal synthetic navigation observations and a single previously recorded cruise.

[Diagnostic plots](comparison.svg) · [Machine-readable results](validation.json)

## Configuration and synthetic XY

Both modes use the preserved FW-A6b.0 cruise bag, the B4 laser profile, the A6a camera and AHRS configuration, and the A6b.0 Plot2 standard-image input. The archive, original sensor observations and original Mode 1 output were read-only. The ROS experiment observer opts into `Initialization_mode=navigation_aided`, `Initialization_handover_policy=fixed_duration` and `Initialization_aiding_duration_s=7.0` with enable at 3.000 s. The existing XY standard deviation is 1.0 m per axis and the observer adds no synthetic measurement noise. Altitude, external speed, raw IMU fusion and GlobalSLAM are disabled. Default initialization parameters remain in production.

The adapter publishes a PointStamped on `/lslam/external_position_xy` from recorded actual payload AHRS truth. It copies geographical ENU x and y and the original 8 ms-grid acquisition stamp. It leaves z at the default value, which the existing callback ignores. It selects the first committed pose in each 100 ms bin, giving nominal 10 Hz with 96 or 104 ms steps after the first sample. That selection uses only the currently received sample. It sent 30 observations before enable and 70 from 3.000 s up to the exclusive 10.000 s cutoff. The synthetic aiding topic and registered evaluation truth are distinct ROS topics. These are ideal diagnostic positions, without a GNSS receiver model.

Mode 2 fit its existing two-second origin history with 21 samples and established the ENU origin at (3.000, −349.970) m. The measurement path applied its existing internal frame conversion. Both runs published one initialization reference at 3.000 s with public odom identity heading registration. Evaluation uses the same payload AHRS truth, epoch origin and heading for both. No fit or scale adjustment was used.

## Actual handover

The component reported `reason=state_time_cutoff`, `handover_done=1`, `ready=1`, `aiding=0` and `degraded=0`. The cutoff was 10.000 s at acquisition, and the estimator state first reported completion at 10.011 s. The last fused observation was stamped 9.904 s. The component reported 100 received, 68 fused and zero post-cutoff rejects. The source sent zero observations at or after the cutoff, and the existing estimator gate independently rejects acquisition stamps at or after that time. There were zero post-cutoff fusions in this run. The test did not inject a late navigation observation.

Mode 2's published estimate at handover was approximately (0.020, 105.097, 0.701) m in public odom. Its estimated body forward velocity was 15.293 m/s. The odometry on either side of the handover, at 9.979 and 10.011 s, advanced 0.486 m in 32 ms and changed body velocity by 0.008 m/s in norm. A 15 m/s aircraft travels 0.480 m in that interval. No reset or new reference epoch appeared. Visual track output continued through terminal operation, with 1,196 packets at or after 10 s. Mode 2 accepted 1,364 visual updates in total, with peaks of 110 tracked features, 55 anchors and 160 published landmarks. Mode 1 accepted 1,228 updates with peaks of 119 features, 54 anchors and 160 landmarks.

| Startup and handover | Mode 1 | Mode 2 |
|---|---:|---:|
| Initial estimated forward velocity | 0.000 m/s | 0.000 m/s |
| First estimated forward velocity ≥14 m/s | 8.715 s | 5.115 s |
| First estimated speed norm ≥14 m/s | 8.683 s | 5.115 s |
| Forward velocity at Mode 2 handover | 14.384 m/s | 15.293 m/s |
| Along-track error at Mode 2 handover | −16.260 m | −0.068 m |
| Final estimated forward velocity | 15.001 m/s | 14.991 m/s |

## Common evaluation windows

The startup-inclusive window starts at the first common odometry stamp, 3.035 s, 35 ms after enable. It ends at the common valid terminal stamp of 52.539 s. Both trajectories are interpolated onto a common 8 ms time grid with explicit endpoints. Ground-truth distance is 742.560 m on this interval. Cross-track values below are positive east and along-track values are positive north.

| Startup-inclusive result | Mode 1 | Mode 2 |
|---|---:|---:|
| Horizontal RMSE | 17.149 m | 1.148 m |
| Vertical RMSE | 0.446 m | 0.585 m |
| 3D RMSE | 17.154 m | 1.288 m |
| Endpoint error | 17.878 m | 0.604 m |
| Endpoint along / cross error | −17.874 / +0.079 m | +0.013 / +0.053 m |
| Estimated distance | 725.262 m | 743.151 m |

The autonomous window starts at exactly 10.000 s for both modes and ends at 52.539 s. Relative evaluation subtracts each trajectory's own position at 10.000 s and uses the same 638.085 m truth distance.

| Autonomous result | Mode 1 | Mode 2 |
|---|---:|---:|
| Absolute error at 10 s | 16.261 m | 0.708 m |
| Absolute terminal error | 17.878 m | 0.604 m |
| Relative 3D displacement RMSE | 1.492 m | 0.222 m |
| Relative endpoint displacement error | 1.622 m | 0.136 m |
| Relative endpoint / truth distance | 0.2542% | 0.0213% |
| Relative endpoint along / cross drift | −1.618 / +0.094 m | +0.083 / +0.033 m |

The velocity plot pairs estimated body-forward velocity with actual payload translational speed, which was 15 m/s along the level route. The activity plot shows published synthetic observation stamps. The component logs supply the actual fused count and the last fused acquisition stamp. Vertical RMSE increased in the aided run, despite the improvement in horizontal position and relative displacement.

## Plot2 and reproduction

The screenshots show actual camera imagery, tracked points, registered truth, estimated trajectory and the local landmark view. The first two are from a short reproduction of the beginning of the same run. The quantitative results use the complete replay. [Aiding at 6.104 s](aided-plot2.png) · [After handover at 11.288 s](handover-plot2.png) · [Near the end at 51.192 s](terminal-plot2.png)

From the repository root, with the ROS workspace built and a working desktop:

```bash
ROS_DOMAIN_ID=108 HOLD_PLOT=1 bash docs/vslam-fw-a6a/replay.sh \
  .fw-a6b0-data/cruise-bag .fw-a6b1a-data/inspect-mode2 3 \
  --standard-images --navigation-aiding-seconds 7

python3 docs/vslam-fw-a6b1a/assess.py \
  .fw-a6b0-data/cruise-replay .fw-a6b1a-data/inspect-mode2 docs/vslam-fw-a6b1a
```

Use a new output directory for each inspection. Plot2's position-error label uses the latest messages and the tables above use time-matched samples. The persistent `.fw-a6b1a-data/mode2/` directory contains the full component logs, timestamped observer records and visual profiling CSV. The short screenshot run is under `.fw-a6b1a-data/early-views/`. The original bag and reference output remain under `.fw-a6b0-data/`.

Changes are confined to the opt-in A6a experiment observer, a playback-end option in the shared experiment replay script, a data-directory ignore entry, and the assessment script, result JSON, plot, screenshots and report in this directory. Four existing LocalSLAM suites passed for external XY, historical attitude and measurement timing. The experiment stops at the user visual-review gate.
