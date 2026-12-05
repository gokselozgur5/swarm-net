"""Feedforward wind gust rejection and attitude tilt compensation."""

from __future__ import annotations

from dataclasses import dataclass
import math

from swarm_net.models import Vec3


def _require_finite(value: float, name: str) -> None:
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")


def _require_finite_vec3(vec: Vec3, name: str) -> None:
    _require_finite(vec.x, f"{name}.x")
    _require_finite(vec.y, f"{name}.y")
    _require_finite(vec.z, f"{name}.z")


@dataclass(frozen=True)
class WindRejectorConfig:
    """Configuration parameters for disturbance observer and tilt compensation."""

    mass_kg: float = 1.5
    drag_coeff: float = 0.45
    observer_gain: float = 5.0
    air_lpf_tau_s: float = 0.15
    feedforward_gain: float = 1.0
    gust_onset_thresh_mps2: float = 1.2
    max_tilt_rad: float = math.radians(30.0)
    gravity_mps2: float = 9.80665

    def __post_init__(self) -> None:
        for attr in ("mass_kg", "observer_gain", "air_lpf_tau_s", "gust_onset_thresh_mps2", "gravity_mps2"):
            val = getattr(self, attr)
            _require_finite(val, attr)
            if val <= 0.0:
                raise ValueError(f"{attr} must be positive")
        _require_finite(self.drag_coeff, "drag_coeff")
        _require_finite(self.feedforward_gain, "feedforward_gain")
        if self.drag_coeff < 0.0 or self.feedforward_gain < 0.0:
            raise ValueError("drag_coeff and feedforward_gain must be non-negative")
        _require_finite(self.max_tilt_rad, "max_tilt_rad")
        if not (0.0 < self.max_tilt_rad < math.pi / 2.0):
            raise ValueError("max_tilt_rad must be in (0, pi/2)")


@dataclass(frozen=True)
class SensorMeasurement:
    """Instantaneous flight velocities, IMU specific force in ENU, and yaw."""

    ground_vel_enu: Vec3
    imu_specific_force_enu: Vec3
    airspeed_vec_enu: Vec3 | None = None
    yaw_rad: float = 0.0

    def __post_init__(self) -> None:
        _require_finite_vec3(self.ground_vel_enu, "ground_vel_enu")
        _require_finite_vec3(self.imu_specific_force_enu, "imu_specific_force_enu")
        if self.airspeed_vec_enu is not None:
            _require_finite_vec3(self.airspeed_vec_enu, "airspeed_vec_enu")
        _require_finite(self.yaw_rad, "yaw_rad")


@dataclass(frozen=True)
class GustEstimate:
    """Estimated ambient wind velocity and external disturbance acceleration."""

    wind_vel_enu: Vec3
    disturbance_accel_enu: Vec3
    gust_magnitude_mps2: float
    gust_active: bool


@dataclass(frozen=True)
class RejectionCommand:
    """Feedforward acceleration rejection and body attitude tilt compensation."""

    feedforward_accel_enu: Vec3
    roll_comp_rad: float
    pitch_comp_rad: float
    thrust_scale: float
    tilt_clamped: bool
    estimate: GustEstimate
