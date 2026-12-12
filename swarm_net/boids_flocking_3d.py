"""3D Reynolds boids flocking controller."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

Vec3 = tuple[float, float, float]


@dataclass(frozen=True)
class BoidState3d:
    """3D position and velocity state for a single boid."""

    pos: Vec3
    vel: Vec3

    def is_valid(self) -> bool:
        return all(math.isfinite(v) for v in (*self.pos, *self.vel))


@dataclass(frozen=True)
class BoidsConfig3d:
    """Configuration for 3D Reynolds boids flocking."""

    neighbor_radius: float = 10.0
    separation_radius: float = 2.0
    sep_weight: float = 1.5
    ali_weight: float = 0.5
    coh_weight: float = 0.5
    max_speed: float = 5.0

    def is_valid(self) -> bool:
        positives = (self.neighbor_radius, self.separation_radius, self.max_speed)
        weights = (self.sep_weight, self.ali_weight, self.coh_weight)
        return all(math.isfinite(x) and x > 0.0 for x in positives) and all(
            math.isfinite(w) and w >= 0.0 for w in weights
        )


def _clamp_speed(v: Vec3, max_speed: float) -> Vec3:
    if not math.isfinite(max_speed):
        raise ValueError("max_speed must be finite")
    speed = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    if speed > max_speed and speed > 0.0:
        s = max_speed / speed
        return (v[0] * s, v[1] * s, v[2] * s)
    return v


def compute_flocking_velocity(
    idx: int, boids: Sequence[BoidState3d], cfg: BoidsConfig3d
) -> Vec3 | None:
    """Computes next 3D velocity for boids[idx] using separation, alignment, and cohesion."""
    if not cfg.is_valid() or idx < 0 or idx >= len(boids) or not boids[idx].is_valid():
        return None
    me = boids[idx]
    sep = [0.0, 0.0, 0.0]
    ali = [0.0, 0.0, 0.0]
    coh = [0.0, 0.0, 0.0]
    sep_n = 0
    nbr_n = 0
    for j, other in enumerate(boids):
        if j == idx or not other.is_valid():
            continue
        dx, dy, dz = me.pos[0] - other.pos[0], me.pos[1] - other.pos[1], me.pos[2] - other.pos[2]
        d2 = dx * dx + dy * dy + dz * dz
        d = math.sqrt(d2)
        if 0.0 < d <= cfg.neighbor_radius:
            nbr_n += 1
            for k, val in enumerate((other.vel, other.pos)):
                if k == 0:
                    ali[0] += val[0]; ali[1] += val[1]; ali[2] += val[2]
                else:
                    coh[0] += val[0]; coh[1] += val[1]; coh[2] += val[2]
            if d <= cfg.separation_radius:
                sep_n += 1
                sep[0] += dx / d2; sep[1] += dy / d2; sep[2] += dz / d2
    out = list(me.vel)
    if sep_n > 0:
        for k in range(3):
            out[k] += cfg.sep_weight * (sep[k] / sep_n)
    if nbr_n > 0:
        for k in range(3):
            out[k] += cfg.ali_weight * (ali[k] / nbr_n - me.vel[k])
            out[k] += cfg.coh_weight * (coh[k] / nbr_n - me.pos[k])
    return _clamp_speed((out[0], out[1], out[2]), cfg.max_speed)
