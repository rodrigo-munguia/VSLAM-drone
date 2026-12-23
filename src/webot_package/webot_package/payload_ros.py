"""Common ROS transport for committed native payload records."""

import argparse
from collections import Counter
from hashlib import sha256
from importlib.resources import files
import json
from math import inf, isclose, tan
from pathlib import Path
from threading import Event, Thread
from time import monotonic

from .mission_result_adapters import quaternion
from .slam_payload import Pose
from .slam_sensors_webots import LASER_MIN, LASER_MAX

TOPICS = {
    "camera": "/payload/image", "info": "/payload/camera_info",
    "ahrs": "/payload/imu", "imu": "/payload/imu_raw", "laser": "/payload/laser_range",
    "clock": "/clock", "static": "/tf_static",
}
NAV_TOPICS = {"nav_xy": "/payload/external_position_xy", "nav_alt": "/payload/navigation_altitude"}
FRAMES = {
    "aircraft": "truth_aircraft", "pivot": "truth_mount", "payload": "payload",
    "camera": "payload_camera_optical", "ahrs": "payload_ahrs",
    "imu": "payload_imu", "laser": "payload_laser",
}
WORLD = "truth_enu"
NSEC = 1_000_000_000


def calibration(camera):
    """Return pinhole calibration in pixel-center coordinates."""
    width, height = camera["width"], camera["height"]
    f = width / (2 * tan(camera["horizontal_fov_rad"] / 2))
    cx, cy = (width - 1) / 2, (height - 1) / 2
    return {"width": width, "height": height, "distortion_model": "plumb_bob",
            "d": [0.] * 5, "k": [f, 0., cx, 0., f, cy, 0., 0., 1.],
            "r": [1., 0., 0., 0., 1., 0., 0., 0., 1.],
            "p": [f, 0., cx, 0., 0., f, cy, 0., 0., 0., 1., 0.]}


def navigation_enabled(native):
    return bool(native["sensors"]["configuration"].get("navigation", {}).get("enabled"))


def provenance(native):
    camera = native["sensors"]["configuration"]["camera"]
    resource = files(__package__).joinpath("payload_resources/calibration/webots-pinhole-default.json")
    raw = resource.read_bytes()
    default = json.loads(raw)
    info = calibration(camera) if camera["enabled"] else None
    geometry = ("width", "height", "horizontal_fov_rad")
    if info and all(camera[key] == default["camera"][key] for key in geometry):
        reference = default["camera_info"]
        if not isclose(reference["k"][0], info["k"][0], rel_tol=1e-12):
            raise ValueError("packaged focal length differs from the resolved projection")
        for key, index in (("k", 0), ("k", 4), ("p", 0), ("p", 5)):
            info[key][index] = reference[key][index]
        if reference != info:
            raise ValueError("packaged camera calibration differs from the resolved projection")
        source = {"id": "webots-pinhole-default", "sha256": sha256(raw).hexdigest()}
    else:
        source = {"id": "resolved_pinhole_projection"} if info else None
    result = {"topics": TOPICS, "frames": FRAMES, "truth_world": WORLD,
              "calibration": info, "calibration_source": source,
              "covariance": "diagonal_white_density_squared_over_period",
              "release": "committed_availability_order", "bag_stamp": "simulation_availability_ns"}
    if navigation_enabled(native):
        result["navigation_topics"] = NAV_TOPICS
    return result


def assign(message, values):
    for field, value in zip(("x", "y", "z", "w"), values):
        setattr(message, field, float(value))


def assign_point(message, values):
    for field, value in zip(("x", "y", "z"), values):
        setattr(message, field, float(value))


def stamp(message, ns):
    message.sec, message.nanosec = divmod(ns, NSEC)


def covariances(sensors):
    period = sensors["effective_sampling_period_ms"]["imu"] / 1000
    profile = sensors["imu"]["profile"]
    result = []
    for group, field in (("gyro", "white_density_rad_s_per_sqrt_hz"),
                         ("accel", "white_density_mps2_per_sqrt_hz")):
        covariance = [0.] * 9
        for i, density in enumerate(profile[group][field]):
            covariance[i * 4] = density ** 2 / period
        result.append(covariance)
    return result


class Messages:
    def __init__(self, native, *, image_encoding="rgb8"):
        from geometry_msgs.msg import PointStamped, PoseStamped, TransformStamped
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import CameraInfo, Image, Imu, Range
        from tf2_msgs.msg import TFMessage

        self.pose_type, self.transform_type = PoseStamped, TransformStamped
        self.point_type = PointStamped
        self.image_encoding = image_encoding
        self.image_mode, self.image_pixel_bytes = {"rgb8": ("RGB", 3), "mono8": ("L", 1)}[image_encoding]
        self.types = dict(zip(TOPICS, (Image, CameraInfo, Imu, Imu, Range, Clock, TFMessage)))
        self.sensors = native["sensors"]
        self.assembly = native["payload"]["configuration"]["assembly"]
        self.info = provenance(native)["calibration"]
        self.covariance = covariances(self.sensors) if "imu" in self.sensors else None

    def static(self):
        message = self.types["static"]()
        for key in ("camera", "ahrs", "imu", "laser"):
            extrinsic = self.assembly["ahrs" if key == "imu" else key]
            transform = self.transform_type()
            transform.header.frame_id, transform.child_frame_id = FRAMES["payload"], FRAMES[key]
            assign(transform.transform.translation, extrinsic["position_m"])
            assign(transform.transform.rotation, extrinsic["quaternion_xyzw"])
            message.transforms.append(transform)
        return message

    def convert(self, key, sample):
        if not sample["valid"] and key != "laser":
            return
        ns = round(sample["measurement_time_s"] * NSEC)
        if key == "navigation":
            x, y, z = sample["position_m"]
            for name, values in (("nav_xy", (x, y, 0.)), ("nav_alt", (0., 0., z))):
                point = self.point_type()
                point.header.frame_id = sample["frame_id"]
                stamp(point.header.stamp, ns)
                assign_point(point.point, values)
                yield name, point
            return
        message = self.types[key]()
        message.header.frame_id = FRAMES[key]
        stamp(message.header.stamp, ns)
        if key == "camera":
            from PIL import Image
            with Image.open(Path(self.sensors["image_directory"]) / sample["file"]) as image:
                if image.size != (self.info["width"], self.info["height"]):
                    raise ValueError("camera image size differs from resolved calibration")
                message.width, message.height = image.size
                message.data = image.convert(self.image_mode).tobytes()
            message.encoding = self.image_encoding
            message.step = message.width * self.image_pixel_bytes
            info = self.types["info"](**self.info)
            info.header = message.header
            yield "info", info
        elif key == "ahrs":
            assign(message.orientation, Pose(quaternion_xyzw=sample["quaternion_xyzw"]).quaternion_xyzw)
            message.angular_velocity_covariance[0] = -1.
            message.linear_acceleration_covariance[0] = -1.
        elif key == "imu":
            message.orientation_covariance[0] = -1.
            assign(message.angular_velocity, sample["gyro_rad_s"])
            assign(message.linear_acceleration, sample["specific_force_mps2"])
            message.angular_velocity_covariance, message.linear_acceleration_covariance = self.covariance
        else:
            message.radiation_type = message.INFRARED
            message.min_range, message.max_range = LASER_MIN, LASER_MAX
            invalid = {"below_minimum": -inf, "no_hit_or_at_limit": inf}
            message.range = sample["range_m"] if sample["valid"] else invalid.get(sample["status"], float("nan"))
        yield key, message

    def tick(self, row):
        ns = round(row["webots_time_s"] * NSEC)
        clock = self.types["clock"]()
        stamp(clock.clock, ns)
        yield "clock", clock
        if row["tick"] == 0:
            yield "static", self.static()
        poses = dict(row["payload"]["actual"])
        poses["imu"] = poses["ahrs"]
        poses["aircraft"] = {"position_m": row["webots_position"],
                             "quaternion_xyzw": quaternion(row["webots_orientation"])}
        for key, pose in poses.items():
            message = self.pose_type()
            message.header.frame_id = WORLD
            stamp(message.header.stamp, ns)
            assign(message.pose.position, pose["position_m"])
            assign(message.pose.orientation, pose["quaternion_xyzw"])
            yield "truth/" + key, message
        for key, sample in row.get("sensors", {}).items():
            yield from self.convert(key, sample)


def stream(trace, finished):
    """Tail complete rows. Recheck EOF after the simulator has exited."""
    while not trace.exists():
        if finished.wait(.02) and not trace.exists():
            raise ValueError(f"missing native payload recording: {trace}")
    with trace.open() as source:
        while True:
            # Observe shutdown before reading so the final read follows the
            # producer's close even if shutdown races an earlier partial line.
            final_read = finished.is_set()
            position = source.tell()
            line = source.readline()
            if line.endswith("\n"):
                row = json.loads(line)
                if "payload" in row and "tick" in row:
                    yield row
                continue
            source.seek(position)
            if final_read:
                if line:
                    raise ValueError("incomplete final native payload row")
                return
            finished.wait(.01)


def open_mcap(bag, topics, types):
    from rosbag2_py import ConverterOptions, SequentialWriter, StorageOptions, TopicMetadata
    from rosbag2_py._storage import QoS

    writer = SequentialWriter()
    writer.open(StorageOptions(uri=str(bag), storage_id="mcap"), ConverterOptions("", ""))
    try:
        for identifier, (key, topic) in enumerate(topics.items()):
            cls = types[key]
            msg_type = cls.__module__.split(".")[0] + "/msg/" + cls.__name__
            profiles = [QoS(1).reliable().transient_local() if key == "static"
                        else QoS(64).reliable().durability_volatile()]
            writer.create_topic(TopicMetadata(id=identifier, name=topic, type=msg_type,
                                              serialization_format="cdr", offered_qos_profiles=profiles))
    except Exception:
        writer.close()
        raise
    return writer


def publish(native, trace, finished, bag=None, ready=None, discovery_s=0.5):
    import rclpy
    from rclpy.context import Context
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rclpy.serialization import serialize_message
    from rclpy.signals import SignalHandlerOptions

    messages = Messages(native)
    context = Context()
    rclpy.init(args=[], context=context, signal_handler_options=SignalHandlerOptions.NO)
    writer = None
    node = None
    started = monotonic()
    try:
        node = rclpy.create_node("independent_payload", context=context)
        topics = dict(TOPICS, **{f"truth/{k}": f"/payload/truth/{k}/pose" for k in FRAMES})
        types = dict(messages.types, **{f"truth/{k}": messages.pose_type for k in FRAMES})
        if navigation_enabled(native):
            topics.update(NAV_TOPICS)
            types.update({key: messages.point_type for key in NAV_TOPICS})
        publishers = {}
        for key, topic in topics.items():
            qos = QoSProfile(depth=64)
            if key == "static":
                qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            publishers[key] = node.create_publisher(types[key], topic, qos)
        finished.wait(discovery_s)
        conflicts = [topic for topic in topics.values() if node.count_publishers(topic) > 1]
        if conflicts:
            raise ValueError(f"conflicting ROS publisher ownership: {conflicts}")
        if bag:
            writer = open_mcap(bag, topics, types)
        if ready:
            ready.set()
        previous = -1
        counts = Counter()
        for row in stream(trace, finished):
            if row["tick"] != previous + 1:
                raise ValueError(f"missing native tick after {previous}")
            previous = row["tick"]
            available = round(row["webots_time_s"] * NSEC)
            for key, message in messages.tick(row):
                publishers[key].publish(message)
                if writer:
                    writer.write(topics[key], serialize_message(message), available)
                counts[key] += 1
        return {"counts": dict(counts), "last_tick": previous, "bridge_wall_s": monotonic() - started}
    finally:
        try:
            if writer:
                writer.close()
        finally:
            if node is not None:
                node.destroy_node()
            context.try_shutdown()


class LiveBridge:
    def __init__(self, native, trace, bag):
        self.finished, self.ready = Event(), Event()
        self.result, self.error = None, None

        def run():
            try:
                self.result = publish(native, trace, self.finished, bag, self.ready)
            except Exception as error:
                self.error = error
                self.ready.set()

        self.thread = Thread(target=run, name="payload-ros")
        self.thread.start()

    def start(self):
        self.ready.wait()
        if self.error:
            raise ValueError(f"payload ROS startup failed: {self.error}") from self.error

    def close(self):
        self.finished.set()
        self.thread.join()
        if self.error:
            raise ValueError(f"payload ROS bridge failed: {self.error}") from self.error
        return self.result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("native_log", type=Path)
    parser.add_argument("--bag", type=Path)
    args = parser.parse_args()
    with args.native_log.open() as source:
        native = json.loads(source.readline())
    trace = Path(native["payload"].get("trace", args.native_log))
    finished = Event()
    finished.set()
    print(json.dumps(publish(native, trace, finished, args.bag)))


if __name__ == "__main__":
    main()
