#!/usr/bin/env python3
"""Fly the Zaca B1 rectangle through the legacy Mavic service interface."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from types import SimpleNamespace

from webot_package.multirotor_payload import stage_payload
from webot_package.multirotor_webots import stage

ROOT = Path(__file__).resolve().parents[2]
WORLD = ROOT / "src/webot_package/worlds/zaca/zaca_aerial.wbt"
ALTITUDE = 52.137
WAYPOINTS = [(-255, -125), (-255, -25), (-105, -25), (-105, -125), (-255, -125)]


def run_native():
    from controller import Supervisor
    from webot_package.multirotor_payload import run_attached
    from webot_package.webot_robot_driver import MavicDriver

    directory = Path(os.environ["ZACA_CAPTURE_DIR"])
    robot = Supervisor()
    driver = MavicDriver()
    driver.init(SimpleNamespace(robot=robot), {})
    for name in ("gps", "gyro", "inertial unit"):
        robot.getDevice(name).enable(8)
    spec = json.loads((directory / "native.json").read_text())
    run_attached(robot, driver, directory, spec)
    robot.simulationQuit(0)


def stage_run(directory):
    profile = {
        "version": 1, "id": "zaca-b1",
        "camera": {"enabled": True, "sampling_period_ms": 32, "width": 480, "height": 270,
                   "horizontal_fov_rad": 1.225810446, "near_m": .2, "far_m": 500},
        "ahrs": {"enabled": True, "sampling_period_ms": 24},
        "imu": {"enabled": True, "sampling_period_ms": 8},
        "laser": {"enabled": True, "sampling_period_ms": 40},
    }
    profile_path = directory / "sensor-profile.json"
    profile_path.write_text(json.dumps(profile))
    options = SimpleNamespace(payload="slam-rigid", sensors=str(profile_path),
                              imu_profile="imu-mems-nominal", imu_seed=42, render=True,
                              log=directory / "aircraft.jsonl")
    native, payload = stage_payload(options, directory)
    world, digest = stage(directory, source=WORLD, payload=payload)
    # Keep the staged Mavic and its physical devices. The legacy service
    # executor has no native guidance heartbeat for the optional monitor.
    world.write_text(world.read_text().rsplit('\nRobot { name "a4a_monitor"', 1)[0])
    (directory / "controllers").unlink()
    ctrl = directory / "controllers/mc_a4a"
    ctrl.mkdir(parents=True)
    (ctrl / "mc_a4a.py").write_text(
        "from acquire_zaca_b1 import run_native\nrun_native()\n"
    )
    native["world_sha256"] = digest
    (directory / "native.json").write_text(json.dumps(native, indent=2))
    Path(native["sensors"]["image_directory"]).mkdir()
    return world, Path(native["payload"]["trace"])


def fly(directory, trace, process):
    import rclpy
    from geometry_msgs.msg import Twist
    from interfaces.msg import UnifiedTrajectoryStatus
    from interfaces.srv import SimpleServ, UnifiedTrajectory

    rclpy.init()
    node = rclpy.create_node("zaca_b1_acquisition")
    status = {}
    node.create_subscription(UnifiedTrajectoryStatus, "/unified_trajectory_status",
                             lambda msg: status.__setitem__(msg.request_id, msg), 10)
    simple = node.create_client(SimpleServ, "/webot_service")
    move = node.create_client(UnifiedTrajectory, "/unified_trajectory")
    velocity = node.create_publisher(Twist, "/cmd_vel", 1)
    latest = {}
    seen = set()
    elevated_ranges = []
    events = []

    def update(stream):
        rclpy.spin_once(node, timeout_sec=.02)
        for _ in range(256):
            offset = stream.tell()
            line = stream.readline()
            if not line.endswith("\n"):
                stream.seek(offset)
                break
            row = json.loads(line)
            latest.update(row)
            seen.update(key for key, sample in row.get("sensors", {}).items() if sample["valid"])
            laser = row.get("sensors", {}).get("laser")
            if laser and laser["valid"] and row["webots_position"][2] > 45:
                elevated_ranges.append(laser["range_m"])

    def wait(stream, predicate, seconds, description):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline and process.poll() is None:
            update(stream)
            if predicate():
                return
        raise RuntimeError(f"timeout or simulator exit while waiting for {description}")

    def service(stream, client, request):
        future = client.call_async(request)
        wait(stream, future.done, 12, "legacy service response")
        return future.result()

    def event(kind, **extra):
        events.append({"time_ns": round(latest["webots_time_s"] * 1e9), "type": kind, **extra})
        (directory / "flight-events.json").write_text(json.dumps(events, indent=2))
        print(events[-1], flush=True)

    def transit(stream, request_id, x, y):
        result = service(stream, move, UnifiedTrajectory.Request(request_id=request_id, x=float(x),
                                                                 y=float(y), z=ALTITUDE))
        if not result.accepted:
            raise RuntimeError(f"legacy trajectory rejected for {x, y}: {result.message}")
        wait(stream, lambda: request_id in status and status[request_id].status >= 3,
             240, f"waypoint {request_id} {x, y}")
        if status[request_id].status != UnifiedTrajectoryStatus.SETTLED:
            raise RuntimeError(status[request_id].message)

    try:
        if not simple.wait_for_service(timeout_sec=40) or not move.wait_for_service(timeout_sec=5):
            raise RuntimeError("legacy driver services did not start")
        deadline = time.monotonic() + 10
        while not trace.exists() and time.monotonic() < deadline:
            time.sleep(.05)
        with trace.open() as rows:
            wait(rows, lambda: {"camera", "ahrs", "imu"} <= seen,
                 15, "physical sensor preflight")
            event("takeoff_start")
            service(rows, simple, SimpleServ.Request(cmd=ord("t")))
            wait(rows, lambda: abs(latest["aircraft_velocity"][2]) < .2
                 and latest["webots_position"][2] > -15.6, 20, "initial lift")
            transit(rows, 1, 0, 0)
            event("altitude_reached")
            transit(rows, 2, *WAYPOINTS[0])
            event("x_sensor_preroll_start")
            start = latest["webots_time_s"] + 3
            wait(rows, lambda: latest["webots_time_s"] >= start, 12, "sensor preroll")
            if not any(30 < value < 100 for value in elevated_ranges):
                raise RuntimeError("no valid optical range measurements before scoring")
            event("estimation_start", interval_id=0)
            start = latest["webots_time_s"] + 3
            wait(rows, lambda: latest["webots_time_s"] >= start, 12, "preparation")
            event("x_preparation_end")
            event("x_scoring_start")
            for index, xy in enumerate(WAYPOINTS[1:], start=3):
                transit(rows, index, *xy)
                print(f"settled {index}: {xy}", flush=True)
            event("x_scoring_end")
            event("estimation_stop", interval_id=0)
            transit(rows, 3 + len(WAYPOINTS), 0, 0)
            event("landing_start")
            service(rows, simple, SimpleServ.Request(cmd=ord("l")))
            wait(rows, lambda: velocity.get_subscription_count() > 0, 5, "legacy landing command subscriber")
            descent = Twist()
            descent.linear.z = -1.0
            velocity.publish(descent)
            wait(rows, lambda: latest["webots_position"][2] < -16.6
                 and abs(latest["aircraft_velocity"][2]) < .15, 160, "landing")
            event("landing_complete")
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("work_dir", type=Path)
    parser.add_argument("--mode", choices=("fast", "realtime"), default="fast")
    args = parser.parse_args()
    directory = args.work_dir.resolve()
    directory.mkdir()
    world, trace = stage_run(directory)
    env = dict(os.environ, ZACA_CAPTURE_DIR=str(directory), WEBOT_DRIVER_LOG_DIR=str(directory))
    env["PYTHONPATH"] = os.pathsep.join((str(Path(__file__).parent), str(ROOT / "src/webot_package"),
                                        env.get("PYTHONPATH", "")))
    env.update(WEBOT_TRAJ_V_MAX_XY="5", WEBOT_TRACKER_V_MAX_XY="5.5")
    with (directory / "webots.log").open("w") as log:
        process = subprocess.Popen(["webots", "--batch", "--minimize", "--stdout", "--stderr",
                                    f"--mode={args.mode}", str(world)], env=env, stdout=log,
                                   stderr=subprocess.STDOUT, start_new_session=True)
        try:
            fly(directory, trace, process)
        finally:
            (directory / "result").touch()
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=8)


if __name__ == "__main__":
    main()
