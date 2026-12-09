"""Polynomial temperature-dependent IMU bias and scale compensator."""

from dataclasses import dataclass
import math
from typing import Sequence, Tuple

Vec3 = Tuple[float, float, float]
Poly2 = Tuple[float, float, float]
AxesPoly2 = Tuple[Poly2, Poly2, Poly2]


@dataclass(frozen=True)
class ImuTempConfig:
    """Configuration for 2nd-order polynomial IMU temperature compensation."""

    ref_temp_c: float
    min_temp_c: float
    max_temp_c: float
    gyro_bias: AxesPoly2
    gyro_scale: AxesPoly2
    accel_bias: AxesPoly2
    accel_scale: AxesPoly2


@dataclass(frozen=True)
class ImuTempSample:
    """Raw or compensated IMU measurement at a given temperature."""

    temp_c: float
    gyro: Vec3
    accel: Vec3


def _eval_poly2(coeffs: Sequence[float], dt: float) -> float:
    c0, c1, c2 = coeffs
    if not (math.isfinite(c0) and math.isfinite(c1) and math.isfinite(c2)):
        raise ValueError("polynomial coefficients must be finite")
    return c0 + c1 * dt + c2 * dt * dt


def _compensate_axes(raw: Vec3, bias_poly: AxesPoly2, scale_poly: AxesPoly2, dt: float) -> Vec3:
    out = []
    for i in range(3):
        val = raw[i]
        if not math.isfinite(val):
            raise ValueError("IMU sample values must be finite")
        bias = _eval_poly2(bias_poly[i], dt)
        scale = _eval_poly2(scale_poly[i], dt)
        out.append((val - bias) * scale)
    return (out[0], out[1], out[2])


def compensate_imu(cfg: ImuTempConfig, sample: ImuTempSample) -> ImuTempSample:
    """Apply 2nd-order polynomial temperature bias and scale compensation."""
    if not (math.isfinite(cfg.ref_temp_c) and math.isfinite(cfg.min_temp_c) and math.isfinite(cfg.max_temp_c)):
        raise ValueError("temperature config bounds must be finite")
    if cfg.min_temp_c > cfg.max_temp_c:
        raise ValueError("min_temp_c must be <= max_temp_c")
    if not math.isfinite(sample.temp_c):
        raise ValueError("temperature must be finite")
    if sample.temp_c < cfg.min_temp_c or sample.temp_c > cfg.max_temp_c:
        raise ValueError("temperature out of range")
    dt = sample.temp_c - cfg.ref_temp_c
    return ImuTempSample(
        temp_c=sample.temp_c,
        gyro=_compensate_axes(sample.gyro, cfg.gyro_bias, cfg.gyro_scale, dt),
        accel=_compensate_axes(sample.accel, cfg.accel_bias, cfg.accel_scale, dt),
    )
