"""External dataset contract version and profile requirements."""
from __future__ import annotations

CONTRACT_VERSION = "vslam-dataset-contract/1.0.0"

# Stream role -> expected ROS type (contract §3)
STREAM_TYPES = {
    "monocular_camera": "sensor_msgs/msg/Image",
    "camera_calibration": "sensor_msgs/msg/CameraInfo",
    "imu_attitude": "sensor_msgs/msg/Imu",
    "altitude_relative": "mavros_msgs/msg/Altitude",
    "fluid_pressure": "sensor_msgs/msg/FluidPressure",
    "downward_range": "sensor_msgs/msg/Range",
    "body_velocity": "geometry_msgs/msg/TwistWithCovarianceStamped",
    "ground_truth_odom": "nav_msgs/msg/Odometry",
    "ground_truth_point": "geometry_msgs/msg/PointStamped",
    "external_navigation_xy": "geometry_msgs/msg/PointStamped",
}

PROFILE_REQUIRED_STREAMS = {
    "localslam_no_velocity": [
        "monocular_camera",
        "imu_attitude",
        "downward_range",
        # altitude: one of altitude_relative | fluid_pressure (checked separately)
    ],
    "localslam_with_velocity": [
        "monocular_camera",
        "imu_attitude",
        "downward_range",
        "body_velocity",
    ],
    "localslam_globalslam": [
        "monocular_camera",
        "imu_attitude",
        "downward_range",
    ],
}

OPTIONAL_STREAMS = [
    "camera_calibration",
    "body_velocity",
    "ground_truth_odom",
    "ground_truth_point",
]