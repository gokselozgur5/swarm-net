"""3D Axis-Aligned Bounding Box (AABB) slab-method raycast intersection solver."""

from dataclasses import dataclass
import math
import sys
from typing import Optional, Tuple

Vec3 = Tuple[float, float, float]


def _validate_vec3(v: Vec3) -> None:
    if len(v) != 3 or not all(math.isfinite(c) for c in v):
        raise ValueError("Vector must contain 3 finite floats")


@dataclass(frozen=True)
class Aabb3d:
    min_pt: Vec3
    max_pt: Vec3

    def __post_init__(self) -> None:
        _validate_vec3(self.min_pt)
        _validate_vec3(self.max_pt)
        if any(lo > hi for lo, hi in zip(self.min_pt, self.max_pt)):
            raise ValueError("AABB min_pt must not exceed max_pt")


@dataclass(frozen=True)
class Ray3d:
    origin: Vec3
    direction: Vec3

    def __post_init__(self) -> None:
        _validate_vec3(self.origin)
        _validate_vec3(self.direction)
        if sum(d * d for d in self.direction) == 0.0:
            raise ValueError("Ray direction must be non-zero")


@dataclass(frozen=True)
class RaycastHit3d:
    t_near: float
    t_far: float
    hit_point: Vec3
    normal: Vec3


def raycast_aabb_3d(ray: Ray3d, aabb: Aabb3d) -> Optional[RaycastHit3d]:
    """Test a 3D ray against an AABB using the slab method."""
    t_min, t_max = -math.inf, math.inf
    hit_normal = [0.0, 0.0, 0.0]

    for axis in range(3):
        d, o = ray.direction[axis], ray.origin[axis]
        if abs(d) < sys.float_info.epsilon:
            if o < aabb.min_pt[axis] or o > aabb.max_pt[axis]:
                return None
            continue
        inv_d = 1.0 / d
        t1 = (aabb.min_pt[axis] - o) * inv_d
        t2 = (aabb.max_pt[axis] - o) * inv_d
        n = [0.0, 0.0, 0.0]
        if t1 > t2:
            t1, t2 = t2, t1
            n[axis] = 1.0
        else:
            n[axis] = -1.0
        if t1 > t_min:
            t_min = t1
            hit_normal = n
        t_max = min(t_max, t2)
        if t_min > t_max:
            return None

    if t_max < 0.0:
        return None
    t_near = max(t_min, 0.0)
    normal = (0.0, 0.0, 0.0) if t_min < 0.0 else (hit_normal[0], hit_normal[1], hit_normal[2])
    hit_point = (
        ray.origin[0] + ray.direction[0] * t_near,
        ray.origin[1] + ray.direction[1] * t_near,
        ray.origin[2] + ray.direction[2] * t_near,
    )
    return RaycastHit3d(t_near=t_near, t_far=t_max, hit_point=hit_point, normal=normal)
