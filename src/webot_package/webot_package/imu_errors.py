"""Independent simulation-time MEMS error process in sensor-frame SI units."""

from dataclasses import dataclass
from hashlib import sha256
from math import sqrt
from random import Random

from .slam_payload import finite_scalar, finite_vector


@dataclass(frozen=True)
class Channel:
    initial_mean: tuple
    initial_sigma: tuple
    white_density: tuple
    random_walk: tuple


class ImuErrors:
    """One private process per recording. Call only for committed scheduled slots."""

    def __init__(self, seed, gyro, accel, period_s):
        self.period_s = finite_scalar(period_s, "IMU period")
        if self.period_s <= 0:
            raise ValueError("IMU period must be positive")
        self.channels = {"gyro": gyro, "accel": accel}
        self.streams = {
            (channel, role): Random(int.from_bytes(
                sha256(f"slam-imu-v1:{seed}:{channel}:{role}".encode()).digest(), "big"))
            for channel in self.channels for role in ("initial", "walk", "white")
        }
        self.bias = {name: tuple(mean + error for mean, error in
                                 zip(config.initial_mean, self._draw(name, "initial", config.initial_sigma)))
                     for name, config in self.channels.items()}
        self.initial_bias = dict(self.bias)
        self.time_s = 0.0

    def _draw(self, channel, role, deviations):
        stream = self.streams[channel, role]
        return tuple(stream.gauss(0, sigma) for sigma in deviations)

    def acquire(self, time_s, ideal):
        time_s = finite_scalar(time_s, "IMU acquisition time")
        dt = time_s - self.time_s
        if dt <= 0:
            raise ValueError("IMU acquisition time must increase")
        if ideal is not None:
            ideal = {name: finite_vector(ideal[name], 3, name) for name in self.channels}
        measured, truth = {}, {}
        for name, config in self.channels.items():
            increment = self._draw(name, "walk", (sigma * sqrt(dt) for sigma in config.random_walk))
            bias = tuple(a+b for a,b in zip(self.bias[name], increment))
            white = self._draw(name, "white", (sigma / sqrt(dt) for sigma in config.white_density))
            self.bias[name] = bias
            truth[name] = {"ideal": ideal[name] if ideal is not None else None, "bias": bias, "white": white}
            if ideal is not None:
                measured[name] = tuple(value + b + n for value, b, n in zip(ideal[name], bias, white))
        self.time_s = time_s
        return measured, truth
