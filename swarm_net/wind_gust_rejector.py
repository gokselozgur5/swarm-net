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


def _vec3_norm(vec: Vec3) -> float:
    return math.sqrt(vec.x * vec.x + vec.y * vec.y + vec.z * vec.z)


def _vec3_lerp(prev: Vec3, target: Vec3, alpha: float) -> Vec3:
    return Vec3(
        prev.x + alpha * (target.x - prev.x),
        prev.y + alpha * (target.y - prev.y),
        prev.z + alpha * (target.z - prev.z),
    )


def estimate_wind_from_velocity(ground_vel_enu: Vec3, airspeed_vec_enu: Vec3) -> Vec3:
    """Compute wind vector in ENU as groundspeed minus airspeed."""
    _require_finite_vec3(ground_vel_enu, "ground_vel_enu")
    _require_finite_vec3(airspeed_vec_enu, "airspeed_vec_enu")
    return Vec3(
        ground_vel_enu.x - airspeed_vec_enu.x,
        ground_vel_enu.y - airspeed_vec_enu.y,
        ground_vel_enu.z - airspeed_vec_enu.z,
    )


def compute_specific_force_residual(
    imu_specific_force_enu: Vec3,
    commanded_accel_enu: Vec3,
    gravity_mps2: float = 9.80665,
) -> Vec3:
    """Return unmodeled external disturbance acceleration in ENU."""
    _require_finite_vec3(imu_specific_force_enu, "imu_specific_force_enu")
    _require_finite_vec3(commanded_accel_enu, "commanded_accel_enu")
    _require_finite(gravity_mps2, "gravity_mps2")
    if gravity_mps2 <= 0.0:
        raise ValueError("gravity_mps2 must be positive")
    return Vec3(
        imu_specific_force_enu.x - commanded_accel_enu.x,
        imu_specific_force_enu.y - commanded_accel_enu.y,
        imu_specific_force_enu.z - (commanded_accel_enu.z + gravity_mps2),
    )


def accel_enu_to_body_tilt(
    accel_enu: Vec3,
    yaw_rad: float,
    gravity_mps2: float = 9.80665,
    max_tilt_rad: float = math.radians(30.0),
) -> tuple[float, float, float, bool]:
    """Convert ENU feedforward acceleration to (roll, pitch, thrust_scale, clamped)."""
    _require_finite_vec3(accel_enu, "accel_enu")
    _require_finite(yaw_rad, "yaw_rad")
    _require_finite(gravity_mps2, "gravity_mps2")
    _require_finite(max_tilt_rad, "max_tilt_rad")
    if gravity_mps2 <= 0.0 or not (0.0 < max_tilt_rad < math.pi / 2.0):
        raise ValueError("Invalid gravity_mps2 or max_tilt_rad")

    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
    a_fwd = cy * accel_enu.x + sy * accel_enu.y
    a_left = -sy * accel_enu.x + cy * accel_enu.y
    if gravity_mps2 + accel_enu.z < 0.1 * gravity_mps2:
        raise ValueError("vertical acceleration must keep effective up at least 0.1 g")
    effective_up = max(gravity_mps2 + accel_enu.z, 0.1 * gravity_mps2)

    roll_raw = math.atan2(-a_left, effective_up)
    pitch_raw = math.atan2(-a_fwd, effective_up)
    tilt_mag = math.hypot(roll_raw, pitch_raw)
    clamped = tilt_mag > max_tilt_rad
    if clamped:
        scale = max_tilt_rad / tilt_mag
        roll_rad = roll_raw * scale
        pitch_rad = pitch_raw * scale
    else:
        roll_rad = roll_raw
        pitch_rad = pitch_raw

    cos_raw = math.cos(roll_rad) * math.cos(pitch_rad)
    if 0.0 < cos_raw < 1e-3:
        raise ValueError("tilt cosine must reach 1e-3")
    cos_tilt = max(cos_raw, 1e-3)
    thrust_scale = (effective_up / gravity_mps2) / cos_tilt
    return roll_rad, pitch_rad, thrust_scale, clamped


class WindGustRejector:
    """Stateful disturbance observer and feedforward wind gust rejector."""

    def __init__(self, config: WindRejectorConfig | None = None) -> None:
        self.config = config or WindRejectorConfig()
        self._disturbance = Vec3(0.0, 0.0, 0.0)
        self._wind = Vec3(0.0, 0.0, 0.0)

    def reset(self) -> None:
        """Reset observer disturbance and ambient wind state."""
        self._disturbance = Vec3(0.0, 0.0, 0.0)
        self._wind = Vec3(0.0, 0.0, 0.0)

    def update(
        self,
        measurement: SensorMeasurement,
        commanded_accel_enu: Vec3 | None = None,
        dt: float = 0.02,
    ) -> RejectionCommand:
        """Advance observer by dt and return feedforward rejection command."""
        _require_finite(dt, "dt")
        if dt <= 0.0:
            raise ValueError("dt must be positive")
        cfg = self.config
        cmd = commanded_accel_enu or Vec3(0.0, 0.0, 0.0)
        residual = compute_specific_force_residual(measurement.imu_specific_force_enu, cmd, cfg.gravity_mps2)
        alpha_obs = 1.0 - math.exp(-cfg.observer_gain * dt)
        self._disturbance = _vec3_lerp(self._disturbance, residual, alpha_obs)
        alpha_air = dt / (cfg.air_lpf_tau_s + dt)
        if measurement.airspeed_vec_enu is not None:
            wind_meas = estimate_wind_from_velocity(measurement.ground_vel_enu, measurement.airspeed_vec_enu)
            self._wind = _vec3_lerp(self._wind, wind_meas, alpha_air)
        elif cfg.drag_coeff > 0.0:
            k_drag = cfg.drag_coeff / cfg.mass_kg
            wind_obs = Vec3(
                measurement.ground_vel_enu.x + self._disturbance.x / k_drag,
                measurement.ground_vel_enu.y + self._disturbance.y / k_drag,
                measurement.ground_vel_enu.z + self._disturbance.z / k_drag,
            )
            self._wind = _vec3_lerp(self._wind, wind_obs, alpha_air)
        gust_mag = _vec3_norm(self._disturbance)
        est = GustEstimate(self._wind, self._disturbance, gust_mag, gust_mag >= cfg.gust_onset_thresh_mps2)
        ff = Vec3(-cfg.feedforward_gain * self._disturbance.x, -cfg.feedforward_gain * self._disturbance.y, -cfg.feedforward_gain * self._disturbance.z)
        roll, pitch, thrust, clamped = accel_enu_to_body_tilt(ff, measurement.yaw_rad, cfg.gravity_mps2, cfg.max_tilt_rad)
        return RejectionCommand(ff, roll, pitch, thrust, clamped, est)
