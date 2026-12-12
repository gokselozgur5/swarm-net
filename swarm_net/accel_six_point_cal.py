"""Six-point accelerometer calibration."""

import math
from dataclasses import dataclass


@dataclass
class AccelSample:
    x: float
    y: float
    z: float


@dataclass
class SixPointSamples:
    pos_x: AccelSample
    neg_x: AccelSample
    pos_y: AccelSample
    neg_y: AccelSample
    pos_z: AccelSample
    neg_z: AccelSample


@dataclass
class AccelCal:
    bias_x: float
    bias_y: float
    bias_z: float
    scale_x: float
    scale_y: float
    scale_z: float


def validate_six_point(samples: SixPointSamples, gravity_mps2: float) -> None:
    if not math.isfinite(gravity_mps2) or gravity_mps2 <= 0.0:
        raise ValueError("gravity_mps2 must be finite and > 0")
    named = (
        ("pos_x", samples.pos_x),
        ("neg_x", samples.neg_x),
        ("pos_y", samples.pos_y),
        ("neg_y", samples.neg_y),
        ("pos_z", samples.pos_z),
        ("neg_z", samples.neg_z),
    )
    for name, sample in named:
        for axis, value in (("x", sample.x), ("y", sample.y), ("z", sample.z)):
            if not math.isfinite(value):
                raise ValueError(f"{name}.{axis} must be finite")
    if (
        samples.pos_x.x == samples.neg_x.x
        or samples.pos_y.y == samples.neg_y.y
        or samples.pos_z.z == samples.neg_z.z
    ):
        raise ValueError("scale denominator is zero")


def calibrate(samples: SixPointSamples, gravity_mps2: float) -> AccelCal:
    validate_six_point(samples, gravity_mps2)
    bias_x = (samples.pos_x.x + samples.neg_x.x) / 2.0
    bias_y = (samples.pos_y.y + samples.neg_y.y) / 2.0
    bias_z = (samples.pos_z.z + samples.neg_z.z) / 2.0
    scale_x = (samples.pos_x.x - samples.neg_x.x) / (2.0 * gravity_mps2)
    scale_y = (samples.pos_y.y - samples.neg_y.y) / (2.0 * gravity_mps2)
    scale_z = (samples.pos_z.z - samples.neg_z.z) / (2.0 * gravity_mps2)
    return AccelCal(bias_x, bias_y, bias_z, scale_x, scale_y, scale_z)


def correct(cal: AccelCal, sample: AccelSample) -> AccelSample:
    if not (
        math.isfinite(sample.x) and math.isfinite(sample.y) and math.isfinite(sample.z)
    ):
        raise ValueError("sample components must be finite")
    if not (
        math.isfinite(cal.scale_x)
        and math.isfinite(cal.scale_y)
        and math.isfinite(cal.scale_z)
    ):
        raise ValueError("scale components must be finite")
    if not (
        math.isfinite(cal.bias_x)
        and math.isfinite(cal.bias_y)
        and math.isfinite(cal.bias_z)
    ):
        raise ValueError("bias components must be finite")
    return AccelSample(
        (sample.x - cal.bias_x) / cal.scale_x,
        (sample.y - cal.bias_y) / cal.scale_y,
        (sample.z - cal.bias_z) / cal.scale_z,
    )


def gravity_residual(sample: AccelSample, gravity_mps2: float) -> float:
    if not math.isfinite(gravity_mps2):
        raise ValueError("gravity_mps2 must be finite")
    if not (
        math.isfinite(sample.x) and math.isfinite(sample.y) and math.isfinite(sample.z)
    ):
        raise ValueError("sample components must be finite")
    return abs(math.hypot(sample.x, sample.y, sample.z) - gravity_mps2)
