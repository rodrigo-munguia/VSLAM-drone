"""Bounded synthetic response, separate from environmental forcing."""

from dataclasses import dataclass
from math import cos, expm1, sin
import re
from pathlib import Path

from .environmental_disturbance import ZERO, fields, identifier, number, strict_json

DEFAULT_RESPONSE = "fw-response-default"
RESPONSE_ROOT = Path(__file__).resolve().parents[1] / "resource" / "disturbance_responses"


@dataclass(frozen=True)
class ResponseConfig:
    id: str
    translation_tau_s: float
    attitude_tau_s: float
    advection_limit_mps: float
    advection_rate_mps2: float
    bank_gain_rad_per_mps: float
    flight_path_gain_rad_per_mps: float
    bank_limit_rad: float
    flight_path_limit_rad: float
    attitude_rate_rad_s: float


@dataclass(frozen=True)
class ResponseState:
    advection: tuple = ZERO
    bank_bias: float = 0.0
    path_bias: float = 0.0


@dataclass(frozen=True)
class EffectiveFlow:
    enu: tuple

    def ground_velocity(self, air_velocity):
        return tuple(a+b for a,b in zip(air_velocity,self.enu))


def response_path(value):
    path = Path(value)
    if re.fullmatch(r"[a-z][a-z0-9-]*", value):
        path = RESPONSE_ROOT / f"{value}.json"
    return path.resolve()


def parse_response(data):
    obj = strict_json(data)
    keys = tuple(ResponseConfig.__dataclass_fields__)
    fields(obj,"version "+" ".join(keys),"fixed-wing response")
    if type(obj["version"]) is not int or obj["version"] != 1:
        raise ValueError("unsupported fixed-wing response version")
    values = {k:number(obj[k],k,positive=not k.endswith("_per_mps"),nonnegative=k.endswith("_per_mps"))
              for k in keys if k != "id"}
    return ResponseConfig(identifier(obj["id"]),**values)


def advance_response(config, state, forcing, air_course, dt):
    if config is None:
        return state, ()
    fluct = forcing.fluctuation
    lateral = -sin(air_course)*fluct[0]+cos(air_course)*fluct[1]
    targets = (*fluct,config.bank_gain_rad_per_mps*lateral,config.flight_path_gain_rad_per_mps*fluct[2])
    labels = ("advection_e","advection_n","advection_up","bank_bias","path_bias")
    limits = (config.advection_limit_mps,)*3+(config.bank_limit_rad,config.flight_path_limit_rad)
    rates = (config.advection_rate_mps2,)*3+(config.attitude_rate_rad_s,)*2
    taus = (config.translation_tau_s,)*3+(config.attitude_tau_s,)*2
    output, saturation = [], []
    for label, old, target, limit, rate, tau in zip(
            labels,(*state.advection,state.bank_bias,state.path_bias),targets,limits,rates,taus):
        clipped = min(limit,max(-limit,target))
        increment = (clipped-old)*(-expm1(-dt/tau))
        applied = min(rate*dt,max(-rate*dt,increment))
        if clipped != target or applied != increment:
            saturation.append(label)
        output.append(old+applied)
    return ResponseState(tuple(output[:3]),*output[3:]),tuple(saturation)


def effective_flow(config, response, forcing):
    fluct = forcing.fluctuation if config is None else response.advection
    return EffectiveFlow(tuple(a+b for a,b in zip(forcing.mean,fluct)))
