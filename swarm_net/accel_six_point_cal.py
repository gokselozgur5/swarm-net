"""6-position static accelerometer bias and axis scale-factor calibrator."""
from dataclasses import dataclass
import math
from typing import Tuple

Vec3 = Tuple[float, float, float]


@dataclass(frozen=True)
class AccelSixPointConfig:
    gravity_mps2: float = 9.80665
    min_axis_span_mps2: float = 5.0
    max_residual_mps2: float = 0.25


@dataclass(frozen=True)
class SixPointReadings:
    pos_x: Vec3
    neg_x: Vec3
    pos_y: Vec3
    neg_y: Vec3
    pos_z: Vec3
    neg_z: Vec3


@dataclass(frozen=True)
class AccelCalParams:
    bias: Vec3
    scale: Vec3
    max_residual_mps2: float


def _check_vec3(v: Vec3) -> None:
    if len(v) != 3 or not all(math.isfinite(x) for x in v):
        raise ValueError("non-finite or invalid vec3 input")


def apply_accel_cal(params: AccelCalParams, raw: Vec3) -> Vec3:
    _check_vec3(raw)
    return (
        (raw[0] - params.bias[0]) * params.scale[0],
        (raw[1] - params.bias[1]) * params.scale[1],
        (raw[2] - params.bias[2]) * params.scale[2],
    )


def gravity_residual(params: AccelCalParams, raw: Vec3, gravity_mps2: float) -> float:
    c = apply_accel_cal(params, raw)
    return abs(math.sqrt(c[0] * c[0] + c[1] * c[1] + c[2] * c[2]) - gravity_mps2)


def calibrate_six_point(r: SixPointReadings, cfg: AccelSixPointConfig = AccelSixPointConfig()) -> AccelCalParams:
    if not (math.isfinite(cfg.gravity_mps2) and cfg.gravity_mps2 > 0.0 and math.isfinite(cfg.min_axis_span_mps2) and cfg.min_axis_span_mps2 > 0.0 and math.isfinite(cfg.max_residual_mps2) and cfg.max_residual_mps2 >= 0.0):
        raise ValueError("invalid config")
    faces = (r.pos_x, r.neg_x, r.pos_y, r.neg_y, r.pos_z, r.neg_z)
    for f in faces:
        _check_vec3(f)
    pairs = ((r.pos_x[0], r.neg_x[0]), (r.pos_y[1], r.neg_y[1]), (r.pos_z[2], r.neg_z[2]))
    bias, scale = [], []
    for pos, neg in pairs:
        span = pos - neg
        if not math.isfinite(span) or span < cfg.min_axis_span_mps2:
            raise ValueError("degenerate axis span")
        bias.append(0.5 * (pos + neg))
        scale.append((2.0 * cfg.gravity_mps2) / span)
    params = AccelCalParams(bias=(bias[0], bias[1], bias[2]), scale=(scale[0], scale[1], scale[2]), max_residual_mps2=0.0)
    max_res = max(gravity_residual(params, f, cfg.gravity_mps2) for f in faces)
    if max_res > cfg.max_residual_mps2:
        raise ValueError("gravity residual exceeded")
    return AccelCalParams(bias=params.bias, scale=params.scale, max_residual_mps2=max_res)
