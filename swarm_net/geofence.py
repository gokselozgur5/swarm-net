"""3D no-fly zone primitives and geofence boundary enforcement."""

from dataclasses import dataclass, field
import math
from typing import Iterable, List

from swarm_net.models import Vec3


@dataclass(frozen=True)
class NoFlyCylinder:
    """Vertical 3D cylindrical no-fly zone."""

    center_x: float
    center_y: float
    radius: float
    min_z: float = 0.0
    max_z: float = float("inf")

    def contains(self, pos: Vec3, margin: float = 0.0) -> bool:
        """Return True if pos lies inside the cylinder plus margin."""
        if pos.z < self.min_z - margin or pos.z > self.max_z + margin:
            return False
        dx = pos.x - self.center_x
        dy = pos.y - self.center_y
        return math.hypot(dx, dy) <= self.radius + margin


@dataclass(frozen=True)
class NoFlyBox:
    """Axis-aligned 3D box no-fly zone."""

    min_corner: Vec3
    max_corner: Vec3

    def contains(self, pos: Vec3, margin: float = 0.0) -> bool:
        """Return True if pos lies inside the box plus margin."""
        return (
            self.min_corner.x - margin <= pos.x <= self.max_corner.x + margin
            and self.min_corner.y - margin <= pos.y <= self.max_corner.y + margin
            and self.min_corner.z - margin <= pos.z <= self.max_corner.z + margin
        )


@dataclass(frozen=True)
class GeofenceBounds:
    """Outer 3D operational bounding box."""

    min_corner: Vec3
    max_corner: Vec3

    def clamp(self, pos: Vec3) -> Vec3:
        """Clamp pos to stay within the operational bounds."""
        return Vec3(
            x=min(max(pos.x, self.min_corner.x), self.max_corner.x),
            y=min(max(pos.y, self.min_corner.y), self.max_corner.y),
            z=min(max(pos.z, self.min_corner.z), self.max_corner.z),
        )
