# FW-A6a · LocalSLAM laser readiness

**Outcome A for recovery of the existing laser measurement path.** Both independent rigid payloads initialized LocalSLAM with the historical laser profile and produced sustained visual updates. The fixed-wing smoke run retained substantial trajectory error. The delayed-initialization control initialized attitude and published odometry but formed no tracked features on this fixture. User visual review remains the next gate.

## Historical and common routing

The B4 experiment used `./launch4.sh` and `config/quad_params_no_velocity_tfa300l.yaml`. Webots `ds_tfa300l` supplied metre-valued Range observations to `WEBOTb::LaserRange_callback`. The bridge checked finite range within [0.1, 150] m, preserved source stamps when supplied, and republished on `/laser_range`. The bringup remapped LocalSLAM's private `~/downward_range` to that laser topic and applied `config/range_sensor_tfa300l.yaml`. Its raw z8 evidence includes 742 post-climb ranges of 7.82–8.30 m and a 116-point cloud. The 20 m historical run also records TFA300-L selection and a dedicated Earth experiment configuration in its launch log. [B4 report](../evidence/lslam_range_b4/REPORT.md) · [20 m launch log](../evidence/gslam_lc_policy_a1_2/raw/run_rect100_revisit80_z20/launch_mission.log)

The A5b payload publishes `/payload/laser_range` with the committed acquisition stamp, the actual slant beam distance, and `payload_laser` frame identity. The new experiment configuration explicitly remaps this topic to the existing Range subscriber and loads the existing B4 profile. Source selection is by the single launch remap. The callback does not infer source from radiation type or frame ID. Its internal `FRAME.range_type="sonar"` is a historical label for either range source. The laser and sonar profiles retain separate routing and bounds. A5b's warning applies to the default configuration, and its implication of a general 6 m limit was too broad.

| Stage | Predicate or behavior |
|---|---|
| Native payload | Valid finite physical observations are 0.1–150 m with the upper limit excluded. Below minimum, no-hit and invalid samples are encoded as −∞, +∞ and NaN. |
| `DownwardRange_std_callback` | Rejects nonfinite observations, preserves the finite distance and header stamp. The message min/max check does not reject finite values. |
| `note_downward_range` | `Range_assoc_min_m < range < Range_assoc_max_m`. Default sonar 0.4–6.0 m. Historical laser override 0.1–150 m, also exclusive. This is a configured association gate after ROS ingestion. |
| `associate_depth_to_frame` | Consumes the pending range once. The pending-range branch has no symmetric range–image time-offset gate. The 100 ms test applies to altitude fallback, which is disabled here. |
| `Visual_update` | Existing range initializer requires `frame.range > Range_init_min_m` (0.5 m), method `undelayed_range`, and speed above the existing B4 floor. |
| `Visual_update_e_init_feat_wr` | Reuses the horizontal-plane range projection and existing Jacobian. `frame.range < Range_sensor_max_range_operation` (120 m for B4) together with the image confidence region chooses in-pattern depth uncertainty. The alternate branch still uses range geometry with the existing out-of-pattern uncertainty. |

The 0.4 and 6 m constants are defaults applied to either source when selected without the laser overlay. The 6 m operation default is separately configurable. The physical sensor bounds, association bounds, initial-depth floor and confidence predicate play distinct roles. The existing laser profile retains its 50 m confidence-pattern definition, 5 m radius at that distance and original B4 initialization uncertainty. Terrain slope, attitude and confidence geometry remain relevant to estimator accuracy.

The C++ probe exercised the production association and initialization predicates at 3, 6, 10, 20, 30 and 50 m, retained the exact values through association, and checked startup/at-limit/nonfinite rejection and the default sonar gate. Real visual feature evidence comes from the estimator runs below. The probe does not exercise feature extraction.

## Configuration and reference

The versioned overlay loads the original B4 profile, uses authoritative CameraInfo (400 × 240, focal lengths 200.159329 px, principal point 199.5/119.5, zero distortion), and keeps the 0.10 m forward camera position and π/2 LocalSLAM extrinsic yaw. Historical attitude initializes the common payload AHRS state. The launch leaves altitude, speed, GPS, external XY and raw IMU aiding disconnected or disabled. Nominal raw IMU remains in the bag.

Plot2 receives a PointStamped derived from the committed payload AHRS ground truth. The adapter subtracts the AHRS position at the exact estimator heading stamp, applies the yaw registration reported in EstimatorReference and adds the public odom initial position. Historical-attitude epochs report identity registration because their state already carries absolute heading. This uses estimator epoch metadata rather than fitting a transform to the resulting trajectory. Numerical errors interpolate ground truth at each odometry timestamp.

## Reproduction and evidence

See the [execution guide](GUIDE.md) for the capture and plot2 commands. The persistent workspace directory `.fw-a6a-data/` holds bags, native logs, image sequences and per-run evidence. The small artifacts delivered with this slice are the report and guide, YAML overlay, capture/replay scripts, ROS observer, numerical summary script, gate probe and plot2 screenshots. The repository ignore rule keeps generated flight data out of Git. Production estimator, sensor and controller code was untouched.

Five existing LocalSLAM CTest suites passed, covering range parameters, horizontal-plane initialization, sensor conversions, historical attitude and calibration. Eighteen existing A5b conversion and launcher tests passed. The standalone association probe also passed.

## Flight and visual smoke results

The fixed-wing capture ran the calm 15 m/s North Authority mission for 14 s. The multirotor used the existing 5 m/s mixed-resume trajectory and retained its validated altitude and controller settings. This puts the sustained multirotor laser observations near 30 m slant range rather than creating a separate 20 m flight. Both captures completed. After enable, valid slant range was 28.75–29.08 m on fixed wing and 23.86–31.63 m over the full multirotor recording.

| Run | Enable | Accepted visual updates | Peak tracked features | Timestamp-matched position RMSE |
|---|---:|---:|---:|---:|
| Fixed-wing laser replay | 2 s | 277 | 135 | 16.72 m |
| Multirotor laser replay, first attempt through 70.4 s | 20 s | 2,131 | 118 | 1.29 m |
| Fixed-wing delayed control | 2 s | 0 | 0 | 103.55 m |
| Fixed-wing live laser check | 2 s | 251 | 135 | 13.02 m |

Each laser run produced tracked features with the range-only initializer selected, camera-aligned ranges above 6 m and altitude fallback off. The delayed control reached historical attitude initialization, but the unaided estimated camera baseline did not grow into a working visual solution on this route. The fixed-wing laser solution moved along the correct northward direction in public odometry yet lagged the truth. Its final timestamp-matched error was 18.54 m in replay. This is an operational smoke result with a substantial position error.

Actual plot2 captures show the [fixed-wing laser track](fixed-plot2.png), [multirotor laser track](multirotor-plot2.png) and [fixed-wing delayed control](fixed-delayed-plot2.png). The trajectories and AHRS ground truth appeared in the XY/XZ/ZY views. The image/feature-overlay pane was empty because plot2 subscribes there to legacy Frame messages, while the common payload supplies standard Image. The screenshots are visual evidence of the trajectory display. Its latest-value position difference is not a timestamp-matched accuracy metric.

The independent live DDS observer received 425/437 camera, 1,700/1,750 AHRS and 340/350 laser messages in the short fixed-wing capture. Missing messages were in the initial 0.4 s, before the enable boundary. Camera stamps were continuous from 0.416 through 13.984 s at 31.25 Hz simulation cadence. The bag writer retained the full counts while LocalSLAM processed 252 visual frames. These counts describe separate acquisition, subscriber reception and estimator consumption. The active-flight observer was exercised on fixed wing. Multirotor observer counts describe replay. No one-way transport latency bound was measured.

The multirotor bag contains all 104.256 s. The observed plot2 replay ended at 70.4 s before bag end, and a second invocation received SIGTERM after reaching 43.752 s. Both reached historical-attitude initialization and produced visual updates. Full-duration estimator output for this multirotor capture remains unverified. [Per-run validation](validation.json)

The next slice is a reviewed estimator experiment focused on fixed-wing scale and startup behavior using these captures. The fixed-wing drift and delayed-control failure should be diagnosed before broader estimator comparisons. FW-A6a stops at the visual review gate.
