"""3-axis accelerometer static gravity-vector roll/pitch estimator."""

from dataclasses import dataclass
import math
import sys


@dataclass(frozen=True)
class AccelTiltConfig:
    """Configuration for accelerometer tilt estimation and dynamic-accel gating."""

    gravity_mps2: float = 9.80665
    max_dyn_accel_mps2: float = 2.0


@dataclass(frozen=True)
class AccelTiltOutput:
    """Estimated roll/pitch angles and dynamic-acceleration gating metadata."""

    roll_rad: float
    pitch_rad: float
    accel_norm_mps2: float
    dyn_accel_dev_mps2: float
    confidence: float
    is_static: bool


def estimate_accel_tilt(
    ax: float,
    ay: float,
    az: float,
    cfg: AccelTiltConfig = AccelTiltConfig(),
) -> AccelTiltOutput:
    """Estimate static roll/pitch from 3-axis accelerometer readings."""
    if not (math.isfinite(ax) and math.isfinite(ay) and math.isfinite(az)):
        raise ValueError("Accelerometer inputs must be finite")
    if not math.isfinite(cfg.gravity_mps2) or cfg.gravity_mps2 <= 0.0:
        raise ValueError("gravity_mps2 must be finite and positive")
    if not math.isfinite(cfg.max_dyn_accel_mps2) or cfg.max_dyn_accel_mps2 < 0.0:
        raise ValueError("max_dyn_accel_mps2 must be finite and non-negative")
    norm = math.sqrt(ax * ax + ay * ay + az * az)
    if norm <= sys.float_info.epsilon:
        raise ValueError("Accelerometer norm must be non-zero")
    roll_rad = math.atan2(ay, az)
    pitch_rad = math.atan2(-ax, math.hypot(ay, az))
    dev = abs(norm - cfg.gravity_mps2)
    is_static = dev <= cfg.max_dyn_accel_mps2
    if cfg.max_dyn_accel_mps2 == 0.0:
        confidence = 1.0 if dev == 0.0 else 0.0
    else:
        confidence = max(0.0, min(1.0, 1.0 - dev / cfg.max_dyn_accel_mps2))
    return AccelTiltOutput(
        roll_rad=roll_rad,
        pitch_rad=pitch_rad,
        accel_norm_mps2=norm,
        dyn_accel_dev_mps2=dev,
        confidence=confidence,
        is_static=is_static,
    )
