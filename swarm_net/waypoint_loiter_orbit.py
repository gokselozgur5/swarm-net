"""3D circular loiter orbit vector-field heading and altitude guidance."""

from dataclasses import dataclass
from enum import Enum
import math


class OrbitDirection(str, Enum):
    CW = "cw"
    CCW = "ccw"


@dataclass(frozen=True)
class LoiterOrbitConfig:
    center_x: float
    center_y: float
    center_z: float
    radius: float
    direction: OrbitDirection = OrbitDirection.CCW
    k_orbit: float = 1.0
    k_alt: float = 0.5
    max_climb_rate: float = 5.0


@dataclass(frozen=True)
class LoiterOrbitCommand:
    heading_rad: float
    cross_track_error: float
    vertical_rate: float
    radial_distance: float


def compute_loiter_orbit(cfg: LoiterOrbitConfig, x: float, y: float, z: float) -> LoiterOrbitCommand:
    vals = (cfg.center_x, cfg.center_y, cfg.center_z, cfg.radius, cfg.k_orbit, cfg.k_alt, cfg.max_climb_rate, x, y, z)
    if not all(math.isfinite(v) for v in vals):
        raise ValueError("Non-finite input in loiter orbit")
    if cfg.radius <= 0.0:
        raise ValueError("Radius must be positive")
    if cfg.k_orbit <= 0.0 or cfg.k_alt < 0.0 or cfg.max_climb_rate <= 0.0:
        raise ValueError("Invalid controller gain")
    dx, dy = x - cfg.center_x, y - cfg.center_y
    d = math.hypot(dx, dy)
    cte = d - cfg.radius
    phi = 0.0 if d < 1e-9 else math.atan2(dy, dx)
    sign = 1.0 if cfg.direction == OrbitDirection.CCW else -1.0
    raw = phi + sign * (math.pi / 2.0 + math.atan(cfg.k_orbit * cte / cfg.radius))
    heading = math.atan2(math.sin(raw), math.cos(raw))
    vz = max(-cfg.max_climb_rate, min(cfg.max_climb_rate, cfg.k_alt * (cfg.center_z - z)))
    return LoiterOrbitCommand(heading, cte, vz, d)
