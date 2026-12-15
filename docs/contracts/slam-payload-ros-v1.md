# Independent SLAM payload ROS contract v1

The unified mission runner enables this interface with `--ros-payload`, independently of aircraft and mount selection. `--ros-bag` additionally records the live adapter output in MCAP. Start with a free ROS domain and leave the legacy ROS/Webots launch outside that domain. The adapter checks for existing publishers on its topics before starting Webots.

| Topic | Type | Reference and content |
|---|---|---|
| `/payload/image` | `sensor_msgs/msg/Image` | `payload_camera_optical`, native PNG pixels decoded to packed RGB8 |
| `/payload/camera_info` | `sensor_msgs/msg/CameraInfo` | Same header as Image, perspective, raw plumb-bob with zero distortion |
| `/payload/imu` | `sensor_msgs/msg/Imu` | `payload_ahrs`, native normalized XYZW active sensor-to-ENU rotation |
| `/payload/imu_raw` | `sensor_msgs/msg/Imu` | `payload_imu`, modeled gyro in rad/s and specific force in m/s² |
| `/payload/laser_range` | `sensor_msgs/msg/Range` | `payload_laser`, infrared, ideal single +X ray, zero angular aperture, 0.1–150 m |
| `/clock` | `rosgraph_msgs/msg/Clock` | Actual committed Webots time, including tick zero |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | Four fixed children of `payload` for the AHRS, IMU, optical and laser frames |
| `/payload/truth/{aircraft,pivot,payload,ahrs,imu,camera,laser}/pose` | `geometry_msgs/msg/PoseStamped` | Actual committed pose in `truth_enu`, metres and XYZW |

The AHRS marks angular velocity and acceleration unavailable with covariance element 0 equal to −1. Its all-zero orientation covariance denotes unspecified uncertainty for the ideal simulator orientation. Raw IMU marks orientation unavailable. Its diagonal covariances represent sample white noise variance, equal to squared density divided by the effective acquisition period. The ideal profile produces all-zero inertial covariance, which conventionally means unspecified covariance to generic ROS consumers. Bias and ideal raw measurements remain exclusively in the native diagnostic record. Laser below-minimum maps to −∞, no hit or at limit to +∞, and other invalid measurements to NaN. Native recording preserves the individual status.

All header times are acquisition or reference times. The centered IMU sample arrives with the next committed tick and keeps its previous-tick stamp. Clock and truth advance at the 8 ms step. Default periods are 32 ms for Image and CameraInfo, 8 ms for AHRS and IMU, and 40 ms for laser. MCAP record times are simulation availability times. ROS DDS can interleave different topics, so consumers associate by header stamp. Bag playback reproduces the recorded clock. Omit the bag player's clock-generation option. Set subscribers to `use_sim_time:=true`.

Transport uses reliable, volatile KeepLast(64) for live data and reliable, transient-local KeepLast(1) for static TF. The simulator owns all acquisition and stepping. The adapter tails committed native rows in order, polls for new data, and drains after Webots exits. Wall-clock release can lag during file buffering, PNG decode, disk writes or DDS backpressure. The native log remains the lossless reference. ROS truth uses pose-only messages. There is no world-to-payload truth TF edge, aircraft-to-payload static edge, or estimator map/odometry publisher.

The resolved sensor profile defines the camera geometry. Default calibration is packaged with the adapter. For other supported rectilinear dimensions and horizontal FOV values, the same pinhole formula populates the manifest and CameraInfo. The default optical pose is 0.10 m forward of the AHRS and the laser is co-located with it. `T_XY` maps coordinates in Y to X. TF supplies fixed internal extrinsics. LocalSLAM uses its own explicit camera extrinsic parameters, documented in the [A5b report](../vslam-fw-a5b/REPORT.md).

No navigation aiding or auxiliary altitude is emitted in the default ROS payload run. Lifecycle metadata can declare planned estimator enable and evaluation times independently of the sensor schedule. Those markers never start an estimator or truncate its potential input history.
