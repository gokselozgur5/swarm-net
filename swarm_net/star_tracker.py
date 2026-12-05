"""Lost-in-space celestial star tracker with triangle matching and Wahba attitude estimation."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

Vec3 = tuple[float, float, float]
Mat3 = tuple[Vec3, Vec3, Vec3]
Quat = tuple[float, float, float, float]


@dataclass(frozen=True)
class CatalogStar:
    """Inertial catalog star identified by ID and unit vector."""

    star_id: int
    unit_vector: Vec3
    magnitude: float = 0.0


@dataclass(frozen=True)
class StarObservation:
    """Body-frame star line-of-sight unit vector and optional weight."""

    unit_vector: Vec3
    weight: float = 1.0


@dataclass(frozen=True)
class StarTrackerConfig:
    """Thresholds for triangle matching, inlier gating, and Wahba fitting."""

    angle_tolerance_rad: float = 0.005
    min_triangle_angle_rad: float = 0.02
    max_triangle_angle_rad: float = 2.8
    min_matched_stars: int = 3
    max_rms_error_rad: float = 0.01
