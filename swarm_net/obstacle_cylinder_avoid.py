"""3D cylindrical obstacle tangent bypass velocity generator."""

from dataclasses import dataclass
import math
from typing import Tuple


@dataclass(frozen=True)
class CylinderObstacle:
    cx: float
    cy: float
    radius: float
    min_z: float
    max_z: float


@dataclass(frozen=True)
class AvoidConfig:
    safety_margin: float = 5.0
    max_speed: float = 15.0
    tangent_gain: float = 1.0
    radial_gain: float = 1.5


def validate_inputs(
    pos: Tuple[float, float, float],
    vel: Tuple[float, float, float],
    obs: CylinderObstacle,
    cfg: AvoidConfig,
) -> None:
    if any(not math.isfinite(v) for v in (*pos, *vel)):
        raise ValueError("non-finite position or velocity")
    if not all(math.isfinite(v) for v in (obs.cx, obs.cy, obs.radius, obs.min_z, obs.max_z)):
        raise ValueError("non-finite obstacle parameter")
    if obs.radius <= 0.0 or obs.min_z > obs.max_z:
        raise ValueError("invalid cylinder geometry")
    if (
        not math.isfinite(cfg.safety_margin) or cfg.safety_margin < 0.0
        or not math.isfinite(cfg.max_speed) or cfg.max_speed <= 0.0
        or not math.isfinite(cfg.tangent_gain) or not math.isfinite(cfg.radial_gain)
    ):
        raise ValueError("invalid avoid config")


def compute_avoid_velocity(
    pos: Tuple[float, float, float],
    vel: Tuple[float, float, float],
    obs: CylinderObstacle,
    cfg: AvoidConfig = AvoidConfig(),
) -> Tuple[float, float, float]:
    validate_inputs(pos, vel, obs, cfg)
    if pos[2] < obs.min_z - cfg.safety_margin or pos[2] > obs.max_z + cfg.safety_margin:
        return vel
    dx, dy = pos[0] - obs.cx, pos[1] - obs.cy
    dist = math.hypot(dx, dy)
    safe_r = obs.radius + cfg.safety_margin
    if dist >= safe_r:
        return vel
    nx, ny = (1.0, 0.0) if dist < 1e-6 else (dx / dist, dy / dist)
    t1x, t1y = -ny, nx
    tx, ty = (t1x, t1y) if (vel[0] * t1x + vel[1] * t1y >= 0.0) else (ny, -nx)
    radial = ((safe_r - dist) / safe_r) * cfg.radial_gain * cfg.max_speed
    if math.hypot(vel[0], vel[1]) < cfg.max_speed * 0.5:
        raise ValueError("horizontal speed must be at least half max_speed")
    tang = max(math.hypot(vel[0], vel[1]), cfg.max_speed * 0.5) * cfg.tangent_gain
    ox, oy, oz = tx * tang + nx * radial, ty * tang + ny * radial, vel[2]
    speed = math.sqrt(ox * ox + oy * oy + oz * oz)
    if speed > cfg.max_speed:
        scale = cfg.max_speed / speed
        ox, oy, oz = ox * scale, oy * scale, oz * scale
    return (ox, oy, oz)
