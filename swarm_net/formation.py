"""Dynamic 3D formation generators for autonomous drone swarms."""

import math
from swarm_net.models import Vec3


def _validate_formation_args(
    count: int, spacing: float, heading: float = 0.0
) -> None:
    """Validate common formation parameters."""
    if count < 0:
        raise ValueError("count must be non-negative")
    if not math.isfinite(spacing) or spacing <= 0.0:
        raise ValueError("spacing must be finite and positive")
    if not math.isfinite(heading):
        raise ValueError("heading must be finite")


def _rotate_xy(dx: float, dy: float, heading: float) -> tuple[float, float]:
    """Rotate a 2D offset vector by heading in radians."""
    cos_h = math.cos(heading)
    sin_h = math.sin(heading)
    return (dx * cos_h - dy * sin_h, dx * sin_h + dy * cos_h)


def line_formation(
    center: Vec3, count: int, spacing: float = 5.0, heading: float = 0.0
) -> list[Vec3]:
    """Generate a centered linear formation along the heading axis."""
    _validate_formation_args(count, spacing, heading)
    if not center.is_finite():
        raise ValueError("center components must be finite")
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
    """Generate a V-shaped formation with the leader at center.

    Odd-indexed wingmen take +y (leader's left in ENU at heading 0) and
    even-indexed wingmen take -y, matching the Rust core convention.
    """
    _validate_formation_args(count, spacing, heading)
    if not center.is_finite():
        raise ValueError("center components must be finite")
    if count == 0:
        return []
    points = [center]
    for i in range(1, count):
        rank = (i + 1) // 2
        side = 1.0 if i % 2 == 1 else -1.0
        rx, ry = _rotate_xy(-rank * spacing, side * rank * spacing, heading)
        points.append(Vec3(center.x + rx, center.y + ry, center.z))
    return points


def grid_formation(
    center: Vec3, count: int, spacing: float = 5.0, heading: float = 0.0
) -> list[Vec3]:
    """Generate a centered square-ish grid formation."""
    _validate_formation_args(count, spacing, heading)
    if not center.is_finite():
        raise ValueError("center components must be finite")
    if count == 0:
        return []
    cols = math.ceil(math.sqrt(count))
    rows = math.ceil(count / cols)
    points: list[Vec3] = []
    for i in range(count):
        r, c = divmod(i, cols)
        dx = (c - (cols - 1) / 2.0) * spacing
        dy = (r - (rows - 1) / 2.0) * spacing
        rx, ry = _rotate_xy(dx, dy, heading)
        points.append(Vec3(center.x + rx, center.y + ry, center.z))
    return points


def ring_formation(
    center: Vec3, count: int, spacing: float = 5.0, heading: float = 0.0
) -> list[Vec3]:
    """Generate a circular ring formation with chord spacing."""
    _validate_formation_args(count, spacing, heading)
    if not center.is_finite():
        raise ValueError("center components must be finite")
    if count == 0:
        return []
    if count == 1:
        return [center]
    radius = spacing / (2.0 * math.sin(math.pi / count))
    points: list[Vec3] = []
    for i in range(count):
        angle = heading + (2.0 * math.pi * i) / count
        points.append(
            Vec3(
                center.x + radius * math.cos(angle),
                center.y + radius * math.sin(angle),
                center.z,
            )
        )
    return points


_GENERATORS = {
    "line": line_formation,
    "vee": vee_formation,
    "grid": grid_formation,
    "ring": ring_formation,
}


def generate_formation(
    kind: str,
    center: Vec3,
    count: int,
    spacing: float = 5.0,
    heading: float = 0.0,
) -> list[Vec3]:
    """Dispatch formation generation by topology name."""
    generator = _GENERATORS.get(kind.lower())
    if generator is None:
        raise ValueError(f"Unknown formation kind: {kind!r}")
    return generator(center, count, spacing=spacing, heading=heading)
