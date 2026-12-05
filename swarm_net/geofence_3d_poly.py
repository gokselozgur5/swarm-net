"""Concave 3D prism geofence containment, signed distance, and push-out recovery."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from typing import Sequence

from swarm_net.models import Vec3

Point2D = tuple[float, float]


class FenceMode(str, Enum):
    """Enforcement polarity of a 3D prism geofence."""

    KEEP_IN = "keep_in"
    KEEP_OUT = "keep_out"


@dataclass(frozen=True)
class GeofenceEvaluation:
    """Result of evaluating a 3D position against a geofence."""

    inside: bool
    signed_distance: float
    push_out: Vec3
    clamped_point: Vec3


def _polygon_area_2d(vertices: Sequence[Point2D]) -> float:
    """Compute signed shoelace area of a 2D polygon."""
    n = len(vertices)
    return 0.5 * sum(
        vertices[i][0] * vertices[(i + 1) % n][1] - vertices[(i + 1) % n][0] * vertices[i][1]
        for i in range(n)
    )


def _validate_vertices(vertices: Sequence[Point2D]) -> tuple[Point2D, ...]:
    """Validate polygon vertex count, finiteness, and non-zero area."""
    pts = tuple((float(x), float(y)) for x, y in vertices)
    if len(pts) < 3 or not all(math.isfinite(x) and math.isfinite(y) for x, y in pts):
        raise ValueError("polygon requires at least 3 finite vertices")
    if abs(_polygon_area_2d(pts)) <= 1e-12:
        raise ValueError("polygon area must be non-zero")
    return pts
