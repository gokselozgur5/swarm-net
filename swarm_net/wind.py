"""3D gust wind field modeling and drift compensation."""

from dataclasses import dataclass
import math

from .models import Vec3


@dataclass(frozen=True)
class WindConfig:
    """Configuration for steady wind and 3D sinusoidal gusts."""

    base_wind: Vec3 = Vec3(0.0, 0.0, 0.0)
    gust_amplitude: Vec3 = Vec3(0.0, 0.0, 0.0)
    gust_frequency_hz: float = 0.25
    spatial_scale_m: float = 20.0
    max_compensation_speed: float = 15.0


class WindField:
    """Spatiotemporal 3D wind vector field with deterministic gusts."""

    def __init__(self, config: WindConfig | None = None) -> None:
        self.config = config or WindConfig()

    def sample(self, position: Vec3, time_s: float) -> Vec3:
        """Return wind velocity vector (m/s) at a 3D position and time."""
        if not (
            math.isfinite(position.x)
            and math.isfinite(position.y)
            and math.isfinite(position.z)
            and math.isfinite(time_s)
        ):
            raise ValueError("position and time_s must be finite")
        cfg = self.config
        if not math.isfinite(cfg.gust_frequency_hz):
            raise ValueError("gust_frequency_hz must be finite")
        if not math.isfinite(cfg.spatial_scale_m):
            raise ValueError("spatial_scale_m must be finite")
        if cfg.spatial_scale_m < 1e-6:
            raise ValueError("spatial_scale_m must be at least 1e-6")
        if not (
            math.isfinite(cfg.gust_amplitude.x)
            and math.isfinite(cfg.gust_amplitude.y)
            and math.isfinite(cfg.gust_amplitude.z)
        ):
            raise ValueError("gust_amplitude must be finite")
        if not (
            math.isfinite(cfg.base_wind.x)
            and math.isfinite(cfg.base_wind.y)
            and math.isfinite(cfg.base_wind.z)
        ):
            raise ValueError("base_wind must be finite")
        omega = 2.0 * math.pi * cfg.gust_frequency_hz
        scale = max(cfg.spatial_scale_m, 1e-6)
        gx = cfg.gust_amplitude.x * math.sin(omega * time_s + position.x / scale)
        gy = cfg.gust_amplitude.y * math.cos(omega * time_s + position.y / scale)
        gz = cfg.gust_amplitude.z * math.sin(omega * time_s + position.z / scale)
        return Vec3(
            cfg.base_wind.x + gx,
            cfg.base_wind.y + gy,
            cfg.base_wind.z + gz,
        )


class DriftCompensator:
    """Computes velocity feedforward to reject wind drift."""

    def __init__(self, field: WindField, gain: float = 1.0) -> None:
        if not math.isfinite(gain):
            raise ValueError("gain must be finite")
        if gain < 0.0:
            raise ValueError("gain must be non-negative")
        if gain > 1.0:
            raise ValueError("gain must not exceed 1")
        self.field = field
        self.gain = max(0.0, min(gain, 1.0))

    def compensate_velocity(
        self,
        desired_velocity: Vec3,
        position: Vec3,
        time_s: float,
    ) -> Vec3:
        """Return wind-compensated airspeed command clamped to max speed."""
        if not (
            math.isfinite(desired_velocity.x)
            and math.isfinite(desired_velocity.y)
            and math.isfinite(desired_velocity.z)
        ):
            raise ValueError("desired_velocity must be finite")
        wind = self.field.sample(position, time_s)
        vx = desired_velocity.x - self.gain * wind.x
        vy = desired_velocity.y - self.gain * wind.y
        vz = desired_velocity.z - self.gain * wind.z
        speed = math.sqrt(vx * vx + vy * vy + vz * vz)
        limit = self.field.config.max_compensation_speed
        if not math.isfinite(limit):
            raise ValueError("max_compensation_speed must be finite")
        limit = max(0.0, limit)
        if limit == 0.0:
            return Vec3(0.0, 0.0, 0.0)
        if speed > limit:
            scale = limit / speed
            return Vec3(vx * scale, vy * scale, vz * scale)
        return Vec3(vx, vy, vz)
