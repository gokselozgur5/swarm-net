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
        cfg = self.config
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
