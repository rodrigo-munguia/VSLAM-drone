"""Load LocalSLAM and plot2, and relate payload truth to the estimator epoch."""

import argparse
import json
from math import cos, sin
from pathlib import Path
import sys

from composition_interfaces.srv import LoadNode
from geometry_msgs.msg import PointStamped, PolygonStamped, PoseStamped
from interfaces.msg import EstimatorReference
from nav_msgs.msg import Odometry
import rclpy
from rclpy.parameter import Parameter
from rcl_interfaces.srv import GetParameters
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Image, Imu, PointCloud2, Range
from std_srvs.srv import SetBool
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools/rosbag_replay"))
from vslam_replay.synthetic_xy import FirstPosePerBin, point_from_pose


def ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--enable-at", type=float, required=True)
    parser.add_argument("--delayed", action="store_true")
    parser.add_argument("--standard-images", action="store_true")
    parser.add_argument(
        "--attitude-representation",
        choices=("euler", "quaternion"),
        default="euler",
    )
    navigation_args = parser.add_mutually_exclusive_group()
    navigation_args.add_argument("--navigation-aiding-seconds", type=float)
    navigation_args.add_argument("--pre-enable-xy", action="store_true")
    navigation_args.add_argument("--navigation-aiding-default", action="store_true")
    args = parser.parse_args()
    if args.navigation_aiding_seconds is not None and not 0 < args.navigation_aiding_seconds < float("inf"):
        parser.error("navigation aiding duration must be finite and positive")
    rclpy.init()
    node = rclpy.create_node("payload_estimator_observer")
    transient = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    loader = node.create_client(LoadNode, "/ComponentManager/_container/load_node")
    assert loader.wait_for_service(timeout_sec=10)

    def load(package, plugin, name, params, remaps):
        request = LoadNode.Request(package_name=package, plugin_name=plugin, node_name=name)
        request.parameters = [Parameter(key, value=value).to_parameter_msg()
                              for key, value in params.items()]
        request.remap_rules = [f"{source}:={target}" for source, target in remaps.items()]
        future = loader.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=8)
        response = future.result()
        assert response and response.success, response

    params = yaml.safe_load(Path("config/quad_params_no_velocity_tfa300l.yaml").read_text())["/lslam"]["ros__parameters"]
    params.update(yaml.safe_load(Path(__file__).with_name("payload-localslam.yaml").read_text()))
    params["Attitude_representation"] = args.attitude_representation
    if args.delayed:
        params["Visual_init_feats_method"] = "delayed"
    if args.standard_images:
        params["Publish_visual_tracks"] = True
    if args.navigation_aiding_default or args.navigation_aiding_seconds is not None:
        params.update(Initialization_mode="navigation_aided",
                      Initialization_handover_policy="fixed_duration")
    if args.navigation_aiding_seconds is not None:
        params["Initialization_aiding_duration_s"] = args.navigation_aiding_seconds
    load("localslam", "localslam::EKFslam", "lslam", params, {
        "/lslam/image": "/payload/image", "/lslam/camera_info": "/payload/camera_info",
        "/lslam/imu": "/payload/imu", "/lslam/downward_range": "/payload/laser_range",
    })
    plot_params = {"Subscribe_global_outputs": False}
    if args.standard_images:
        plot_params["Image_input"] = "standard"
    load("plot2", "plot2::PLOTscene2", "plot2", plot_params, {
        "/odometry": "/lslam/odometry", "/path": "/lslam/path", "/landmarks": "/lslam/landmarks",
        "/GT_topic": "/payload_evaluation/ground_truth",
        "/plot2/image": "/payload/image", "/plot2/image_tracks": "/lslam/image_tracks",
    })

    publisher = node.create_publisher(PointStamped, "/payload_evaluation/ground_truth", 20)
    enable = node.create_client(SetBool, "/lslam/enable")
    navigation = None
    duration = args.navigation_aiding_seconds
    if args.navigation_aiding_default:
        query = node.create_client(GetParameters, "/lslam/get_parameters")
        assert query.wait_for_service(timeout_sec=5)
        response = query.call_async(GetParameters.Request(names=["Initialization_aiding_duration_s"]))
        rclpy.spin_until_future_complete(node, response, timeout_sec=5)
        assert response.result() and len(response.result().values) == 1
        duration = response.result().values[0].double_value
        assert 0 < duration < float("inf")
        node.destroy_client(query)
    if args.pre_enable_xy or duration is not None:
        navigation = node.create_publisher(PointStamped, "/lslam/external_position_xy", 10)
        cutoff_ns = round((args.enable_at + (duration or 0.0)) * 10**9)
    selection = FirstPosePerBin(cutoff_ns) if navigation else None
    history = {}
    reference = None
    enabled = False
    with args.output.open("w", buffering=1) as logs:
        def record(kind, **fields):
            logs.write(json.dumps(dict(kind=kind, **fields))+"\n")

        if args.navigation_aiding_default:
            record("aiding_default", duration_s=duration, cutoff_ns=cutoff_ns)

        def accept_reference(msg):
            nonlocal reference
            reference = msg if msg.valid and msg.heading_valid else None
            if reference:
                record("reference", k=ns(msg.heading_stamp), yaw=msg.yaw_enu_equivalent)

        def truth(msg):
            nonlocal enabled
            stamp = ns(msg.header.stamp)
            p = msg.pose.position
            history[stamp] = (p.x, p.y, p.z)
            record("truth", k=stamp, xyz=history[stamp])
            # First committed pose in each 100 ms bin. Keep the original
            # acquisition stamp and give Mode 2 absolute ENU XY to normalize.
            if selection and selection.accept(stamp):
                navigation.publish(point_from_pose(msg.header, p))
                record("synthetic_xy", k=stamp, xy=[p.x,p.y])
            if not enabled and stamp >= args.enable_at*10**9:
                enabled = True
                future = enable.call_async(SetBool.Request(data=True))
                future.add_done_callback(lambda reply: record("enable", k=stamp,
                                                               success=reply.result().success))
            if reference is None:
                return
            origin = history.get(ns(reference.heading_stamp))
            if origin is None:
                return
            x,y,z = (a-b for a,b in zip(history[stamp],origin))
            yaw = reference.yaw_enu_equivalent
            point = PointStamped(header=msg.header)
            point.header.frame_id = "odom"
            point.point.x = cos(yaw)*x+sin(yaw)*y+reference.robot_init_x
            point.point.y = -sin(yaw)*x+cos(yaw)*y-reference.robot_init_y
            point.point.z = z-reference.robot_init_z
            publisher.publish(point)
            record("aligned", k=stamp, xyz=[point.point.x,point.point.y,point.point.z])

        def odometry(msg):
            p = msg.pose.pose.position
            velocity = msg.twist.twist.linear
            record("odom", k=ns(msg.header.stamp), xyz=[p.x,p.y,p.z],
                   body_velocity=[velocity.x,velocity.y,velocity.z])

        def receipt(kind):
            def receive(msg):
                record(kind, k=ns(msg.header.stamp))
            return receive

        if args.standard_images:
            node.create_subscription(
                PolygonStamped, "/lslam/image_tracks",
                lambda msg: record("tracks", k=ns(msg.header.stamp),
                                   features=sum(p.z == 0 for p in msg.polygon.points),
                                   anchors=sum(p.z == 1 for p in msg.polygon.points)), 256)
        node.create_subscription(EstimatorReference, "/lslam/estimator_reference", accept_reference, transient)
        node.create_subscription(PoseStamped, "/payload/truth/ahrs/pose", truth, 256)
        node.create_subscription(Odometry, "/lslam/odometry", odometry, 256)
        node.create_subscription(PointCloud2, "/lslam/landmarks",
                                 lambda msg: record("landmarks", k=ns(msg.header.stamp), n=msg.width*msg.height), 256)
        for kind, typ, topic in (("image",Image,"image"), ("ahrs",Imu,"imu"), ("laser",Range,"laser_range")):
            node.create_subscription(typ, "/payload/"+topic, receipt(kind), 256)
        args.output.with_suffix(".ready").touch()
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
