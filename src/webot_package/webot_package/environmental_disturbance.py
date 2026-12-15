"""Finite ENU gusts and immutable simulation-time Gaussian forcing."""

from dataclasses import dataclass
from hashlib import sha256
import json
from math import ceil, cos, exp, expm1, floor, hypot, isfinite, pi, sqrt
from random import Random
import re

from .environmental_wind import ConstantWind, parse_disturbance

LATTICE_S = 0.05
LATTICE_VERSION = "gauss-markov-enu-v1"
ZERO = (0.0, 0.0, 0.0)


def strict_json(data):
    def unique(pairs):
        values = {}
        for key, value in pairs:
            if key in values:
                raise ValueError(f"duplicate configuration key: {key}")
            values[key] = value
        return values
    return json.loads(data, object_pairs_hook=unique)


def fields(obj, expected, context):
    if not isinstance(obj, dict) or set(obj) != set(expected.split()):
        raise ValueError(f"{context} requires exactly these keys: {expected}")


def identifier(value):
    if not isinstance(value, str) or not re.fullmatch(r"[a-z][a-z0-9-]*", value):
        raise ValueError("configuration and gust ids must use lower-case hyphenated names")
    return value


def number(value, name, *, positive=False, nonnegative=False):
    if (type(value) not in (int, float) or not isfinite(value)
            or positive and value <= 0 or nonnegative and value < 0):
        raise ValueError(f"{name} must be finite and within its declared range")
    return float(value)


def vector(value, name, **constraints):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError(f"{name} must have three ENU components")
    result = tuple(number(v, name, **constraints) for v in value)
    if not isfinite(hypot(*result)):
        raise ValueError(f"{name} magnitude must be finite")
    return result


def seed_value(value):
    if type(value) is not int or not 0 <= value < 2**64:
        raise ValueError("disturbance seed must be an unsigned 64-bit integer")
    return value


@dataclass(frozen=True)
class Gust:
    id: str
    start_time_s: float
    peak_enu_mps: tuple
    rise_time_s: float
    hold_time_s: float
    decay_time_s: float

    def at(self, time):
        t = time-self.start_time_s
        rise, hold, decay = self.rise_time_s, self.hold_time_s, self.decay_time_s
        if t <= 0 or t >= rise+hold+decay:
            return ZERO
        if t < rise:
            gain = .5*(1-cos(pi*t/rise))
        elif t <= rise+hold:
            gain = 1.0
        else:
            gain = .5*(1+cos(pi*(t-rise-hold)/decay))
        return tuple(gain*v for v in self.peak_enu_mps)


@dataclass(frozen=True)
class Environment:
    version: int
    id: str
    mean: ConstantWind
    seed: int | None = None
    gusts: tuple[Gust, ...] = ()
    sigma: tuple = ZERO
    correlation_s: tuple = (1., 1., 1.)

    @property
    def fluctuates(self):
        return any(any(g.peak_enu_mps) for g in self.gusts) or any(self.sigma)

    def timeline(self, horizon_s):
        if not any(self.sigma):
            return Timeline(self, ())
        count = ceil(horizon_s/LATTICE_S)+2
        if count > 1_000_000:
            raise ValueError("turbulence horizon exceeds the A3c lattice capacity")
        rng = [Random(int.from_bytes(sha256(f"{LATTICE_VERSION}:{self.seed}:{axis}".encode()).digest(), "big"))
               for axis in "enu"]
        a = [exp(-LATTICE_S/tau) for tau in self.correlation_s]
        innovation = [sigma*sqrt(-expm1(-2*LATTICE_S/tau))
                      for sigma,tau in zip(self.sigma,self.correlation_s)]
        current = tuple(sigma*r.gauss(0,1) for sigma,r in zip(self.sigma,rng))
        nodes = [current]
        for _ in range(count-1):
            current = tuple(k*x+b*r.gauss(0,1) for k,x,b,r in zip(a,current,innovation,rng))
            nodes.append(current)
        return Timeline(self, tuple(nodes))


@dataclass(frozen=True)
class Forcing:
    mean: tuple
    gust: tuple
    turbulence: tuple

    @property
    def fluctuation(self):
        return tuple(a+b for a,b in zip(self.gust,self.turbulence))

    @property
    def total(self):
        return tuple(a+b for a,b in zip(self.mean,self.fluctuation))


@dataclass(frozen=True)
class Timeline:
    environment: Environment
    nodes: tuple

    def at(self, time):
        gust = tuple(map(sum, zip(*(g.at(time) for g in self.environment.gusts)))) if self.environment.gusts else ZERO
        noise = ZERO
        if self.nodes:
            knot = time/LATTICE_S
            index = floor(knot)
            if not 0 <= index < len(self.nodes)-1:
                raise ValueError("simulation time exceeds staged turbulence lattice")
            f = knot-index
            noise = tuple(a+f*(b-a) for a,b in zip(self.nodes[index],self.nodes[index+1]))
        return Forcing(self.environment.mean.enu_mps,gust,noise)


def parse_environment(data, seed_override=None):
    obj = json.loads(data)
    if isinstance(obj,dict) and obj.get("version") == 1:
        name, wind = parse_disturbance(data)
        if seed_override is not None:
            raise ValueError("--disturbance-seed requires a V2 disturbance")
        return Environment(1,name,wind)
    obj = strict_json(data)
    fields(obj,"version id seed mean_wind_enu_mps gusts turbulence","V2 disturbance")
    if type(obj["version"]) is not int or obj["version"] != 2:
        raise ValueError("unsupported disturbance version")
    seed = seed_value(obj["seed"])
    if seed_override is not None:
        seed = seed_value(seed_override)
    gusts = []
    if not isinstance(obj["gusts"],list):
        raise ValueError("gusts must be a list")
    for g in obj["gusts"]:
        fields(g,"id start_time_s peak_enu_mps rise_time_s hold_time_s decay_time_s","gust")
        gust = Gust(identifier(g["id"]),number(g["start_time_s"],"gust start",nonnegative=True),
                    vector(g["peak_enu_mps"],"gust peak"),number(g["rise_time_s"],"gust rise",positive=True),
                    number(g["hold_time_s"],"gust hold",nonnegative=True),
                    number(g["decay_time_s"],"gust decay",positive=True))
        if not isfinite(gust.start_time_s+gust.rise_time_s+gust.hold_time_s+gust.decay_time_s):
            raise ValueError("gust end time must be finite")
        gusts.append(gust)
    if len({g.id for g in gusts}) != len(gusts):
        raise ValueError("duplicate gust id")
    turbulence = obj["turbulence"]
    fields(turbulence,"enabled model sigma_enu_mps correlation_time_enu_s","turbulence")
    if type(turbulence["enabled"]) is not bool or turbulence["model"] != "gauss_markov":
        raise ValueError("turbulence requires boolean enabled and model gauss_markov")
    sigma = vector(turbulence["sigma_enu_mps"],"sigma",nonnegative=True)
    tau = vector(turbulence["correlation_time_enu_s"],"correlation time",positive=True)
    return Environment(2,identifier(obj["id"]),ConstantWind(obj["mean_wind_enu_mps"]),seed,
                       tuple(gusts),sigma if turbulence["enabled"] else ZERO,tau)
