#!/usr/bin/env bash
set -eo pipefail
out=${1:?pass a campaign output directory}
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export ROS_LOG_DIR="$out/interface-logs" ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-86}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 run rclcpp_components component_container >"$out/localslam-interface.console" 2>&1 &
container=$!
trap 'kill "$container" 2>/dev/null || true; wait "$container" || true' EXIT
timeout 20s python3 - <<'PYTHON'
from composition_interfaces.srv import LoadNode
import rclpy
from rclpy.parameter import Parameter

rclpy.init()
node = rclpy.create_node("payload_interface_smoke")
loader = node.create_client(LoadNode, "/ComponentManager/_container/load_node")
assert loader.wait_for_service(timeout_sec=10), "component container unavailable"
request = LoadNode.Request(package_name="localslam", plugin_name="localslam::EKFslam", node_name="EKFslam")
parameters = {
    "Sensor_input_mode": "standard", "use_sim_time": True, "Calibration_source": "camera_info",
    "Camera_info_image_path": "raw", "Camera_info_expected_frame_id": "payload_camera_optical",
    "Altitude_update": False, "Speed_update": False, "Visual_init_feats_method": "delayed",
    "Initialization_mode": "historical_attitude",
}
request.parameters = [Parameter(key, value=value).to_parameter_msg() for key, value in parameters.items()]
request.remap_rules = [f"/EKFslam/{key}:=/payload/{key}" for key in ("image", "camera_info", "imu")]
future = loader.call_async(request)
rclpy.spin_until_future_complete(node, future, timeout_sec=5)
response = future.result()
assert response is not None and response.success, response
node.destroy_node()
rclpy.shutdown()
PYTHON
# Feed a short calibration/history window with the estimator disabled.
status=0
timeout -s INT 6s ros2 bag play "$out/e1-bag" --delay 1 --rate 1 || status=$?
[[ "$status" == 0 || "$status" == 124 ]]
grep -F 'CameraInfo applied' "$out/localslam-interface.console"
