"""Native device hierarchy and acquisition at verified Webots boundaries."""

from collections import deque
from math import isfinite
from pathlib import Path

from .imu_errors import ImuErrors
from .nav_errors import NavigationErrors
from .slam_payload import Pose, rotate, _inverse, _log, _multiply
from .slam_payload_webots import axis_angle

LASER_MIN = .1
LASER_MAX = 150.
# Camera device forward / left / up expressed in optical right / down / forward.
CAMERA_ROTATION = (.5, -.5, .5, .5)


def device_scene(profile, *, probe_native_imu=False):
    scenes = {}
    if profile["camera"]["enabled"]:
        c = profile["camera"]
        rotation = " ".join(map(str, axis_angle(CAMERA_ROTATION)))
        scenes["camera"] = (f'Camera {{ name "slam_camera" rotation {rotation} '
                            f'width {c["width"]} height {c["height"]} fieldOfView {c["horizontal_fov_rad"]} '
                            f'near {c["near_m"]} far {c["far_m"]} noise 0 }}')
    inertial = []
    if profile["ahrs"]["enabled"]:
        inertial.append('InertialUnit { name "slam_ahrs" noise 0 }')
    if probe_native_imu and profile["imu"]["enabled"]:
        inertial.extend(('Gyro { name "slam_gyro" }', 'Accelerometer { name "slam_accel" }'))
    scenes["ahrs"] = "\n".join(inertial)
    if profile["laser"]["enabled"]:
        scenes["laser"] = ('DistanceSensor { name "slam_laser" type "laser" numberOfRays 1 '
                            'aperture 0 lookupTable [ 0 0 0, 150 150 0 ] }')
    return scenes


def ideal_inertial(before, middle, after, dt, gravity):
    """Centered two-step estimate in the middle sample's inertial frame."""
    q0, qc, q1 = (p.quaternion_xyzw for p in (before, middle, after))
    angle = _log(_multiply(_inverse(q0), q1))
    gyro = rotate(_multiply(_inverse(qc), q0), tuple(x/(2*dt) for x in angle))
    specific = tuple(((b-c) - (c-a))/dt**2 + (gravity if i == 2 else 0.0)
                     for i,(a,c,b) in enumerate(zip(before.position_m, middle.position_m, after.position_m)))
    return {"gyro": gyro, "accel": rotate(_inverse(qc), specific)}


def laser_status(value):
    if not isfinite(value) or value < 0:
        return "invalid"
    if value < LASER_MIN:
        return "below_minimum"
    if value >= LASER_MAX:
        return "no_hit_or_at_limit"
    return "valid"


class SensorRecorder:
    """The mission controller calls this after each verified pose commit."""

    def __init__(self, supervisor, profile, metadata, channels, step_ms, gravity):
        self.profile = profile
        self.dt = int(step_ms)/1000
        self.gravity = gravity
        self.output = Path(metadata["image_directory"]) if profile["camera"]["enabled"] else None
        self.history = deque(maxlen=3)
        self.last_tick = -1
        self.period = {key: value["sampling_period_ms"]//int(step_ms) for key,value in profile.items()
                       if isinstance(value, dict) and value["enabled"]}
        self.devices = {}
        self.errors = None
        self.navigation = None
        if "navigation" in self.period:
            nav = profile["navigation"]
            self.nav_config = {"reference": nav.get("reference", "payload_ahrs"),
                               "frame_id": nav.get("frame_id", "odom")}
            self.navigation = NavigationErrors(nav["seed"], nav["sigma_xy_m"], nav["sigma_z_m"])
            self.nav_identity = {"frame_id": self.nav_config["frame_id"], "reference": self.nav_config["reference"],
                                 "seed": nav["seed"], "sigma_xy_m": nav["sigma_xy_m"],
                                 "sigma_z_m": nav["sigma_z_m"]}
        for stream, names in (("camera", ("camera",)), ("ahrs", ("ahrs",)),
                              ("laser", ("laser",))):
            if stream not in self.period:
                continue
            for name in names:
                device = supervisor.getDevice(f"slam_{name}")
                if device is None:
                    raise RuntimeError(f"missing payload device slam_{name}")
                device.enable(profile[stream]["sampling_period_ms"])
                self.devices[name] = device
        if channels:
            self.errors = ImuErrors(metadata["imu"]["seed"], **channels, period_s=self.period["imu"]*self.dt)
            self.imu_identity = {"profile_id": metadata["imu"]["id"], "seed": metadata["imu"]["seed"],
                                 "ideal_sources": metadata["imu"]["ideal_sources"]}

    def _stamp(self, stream, tick, read_tick, frame, source):
        return {"sequence": tick//self.period[stream]-1, "pose_tick": tick,
                "requested_time_s": tick*self.dt, "measurement_time_s": tick*self.dt,
                "readout_time_s": read_tick*self.dt, "available_time_s": read_tick*self.dt,
                "frame": frame, "source": source}

    def read(self, row):
        tick = row["tick"]
        if tick == self.last_tick:
            return
        if tick != self.last_tick + 1:
            raise RuntimeError("sensor recorder requires contiguous committed ticks")
        self.last_tick = tick
        if tick == 0:
            self.history.append(Pose(**row["payload"]["actual"]["ahrs"]))
            return
        records = {}
        for stream, frame in (("camera", "C"), ("ahrs", "A"), ("laser", "L")):
            if stream not in self.period or tick % self.period[stream]:
                continue
            device = self.devices[stream]
            record = self._stamp(stream, tick, tick, frame, "native_webots")
            if stream == "camera":
                file = self.output / f"camera-{record['sequence']:06d}.png"
                if not device.getImage() or device.saveImage(str(file), 100) != 0:
                    raise RuntimeError(f"camera acquisition failed at verified tick {tick}")
                record.update(valid=True, file=file.name, width=device.getWidth(), height=device.getHeight(),
                              encoding="png_rgb", device_encoding="bgra8")
            elif stream == "ahrs":
                q = device.getQuaternion()
                valid = len(q) == 4 and all(map(isfinite, q))
                record.update(valid=valid, quaternion_xyzw=q if valid else None)
            else:
                distance = device.getValue()
                status = laser_status(distance)
                record.update(valid=status == "valid", status=status,
                              range_m=distance if status == "valid" else None,
                              native_m=distance if isfinite(distance) else None)
            records[stream] = record
        if self.errors:
            self.history.append(Pose(**row["payload"]["actual"]["ahrs"]))
            center = tick-1
            if center > 0 and center % self.period["imu"] == 0:
                ideal = ideal_inertial(*self.history, self.dt, self.gravity)
                valid = all(isfinite(value) for axis in ideal.values() for value in axis)
                measured, truth = self.errors.acquire(center*self.dt, ideal if valid else None)
                stamp = self._stamp("imu", center, tick, "I", "kinematic_ideal")
                records["imu"] = {**stamp, **self.imu_identity, "valid": valid,
                                  "gyro_rad_s": measured.get("gyro"), "specific_force_mps2": measured.get("accel")}
                row["imu_truth"] = {**stamp, **self.imu_identity, **truth}
        if self.navigation and tick % self.period["navigation"] == 0:
            if self.nav_config["reference"] == "aircraft_body":
                reference = row["webots_position"]
            else:
                reference = row["payload"]["actual"]["ahrs"]["position_m"]
            measured, truth = self.navigation.acquire(tick*self.dt, reference)
            stamp = self._stamp("navigation", tick, tick, "N", "simulated_navigation")
            records["navigation"] = {**stamp, **self.nav_identity, "valid": True, "position_m": measured}
            row["navigation_truth"] = {**stamp, **self.nav_identity, **truth}
        if records:
            row["sensors"] = records
