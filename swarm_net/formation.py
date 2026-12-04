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
