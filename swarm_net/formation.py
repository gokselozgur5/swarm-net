"""Dynamic 3D formation generators for autonomous drone swarms."""

import math
from swarm_net.models import Vec3


def _validate_formation_args(count: int, spacing: float) -> None:
    """Validate common formation parameters."""
    if count < 0:
        raise ValueError("count must be non-negative")
    if spacing <= 0.0:
        raise ValueError("spacing must be positive")


def _rotate_xy(dx: float, dy: float, heading: float) -> tuple[float, float]:
    """Rotate a 2D offset vector by heading in radians."""
    cos_h = math.cos(heading)
    sin_h = math.sin(heading)
    return (dx * cos_h - dy * sin_h, dx * sin_h + dy * cos_h)


def line_formation(
    center: Vec3, count: int, spacing: float = 5.0, heading: float = 0.0
) -> list[Vec3]:
    """Generate a centered linear formation along the heading axis."""
    _validate_formation_args(count, spacing)
    if count == 0:
        return []
    half = (count - 1) / 2.0
    points: list[Vec3] = []
    for i in range(count):
        rx, ry = _rotate_xy((i - half) * spacing, 0.0, heading)
        points.append(Vec3(center.x + rx, center.y + ry, center.z))
    return points


def vee_formation(
    center: Vec3, count: int, spacing: float = 5.0, heading: float = 0.0
) -> list[Vec3]:
    """Generate a V-shaped formation with the leader at center."""
    _validate_formation_args(count, spacing)
    if count == 0:
        return []
    points = [center]
    for i in range(1, count):
        rank = (i + 1) // 2
        side = -1.0 if i % 2 == 1 else 1.0
        rx, ry = _rotate_xy(-rank * spacing, side * rank * spacing, heading)
        points.append(Vec3(center.x + rx, center.y + ry, center.z))
    return points
