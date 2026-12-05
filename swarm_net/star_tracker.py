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


@dataclass(frozen=True)
class AttitudeEstimate:
    """Body-from-inertial attitude estimate and matching diagnostics."""

    valid: bool
    reason: str
    rotation_matrix: Mat3
    quaternion: Quat
    matched_star_ids: tuple[int, ...]
    inlier_count: int
    rms_error_rad: float
    confidence: float


def validate_star_tracker_config(cfg: StarTrackerConfig) -> None:
    """Validate star tracker angle and matching thresholds."""
    if not (0.0 < cfg.angle_tolerance_rad < math.pi / 4.0):
        raise ValueError("angle_tolerance_rad must be in (0, pi/4)")
    if not (0.0 < cfg.min_triangle_angle_rad < cfg.max_triangle_angle_rad <= math.pi):
        raise ValueError("Require 0 < min_triangle_angle_rad < max_triangle_angle_rad <= pi")
    if cfg.min_matched_stars < 3:
        raise ValueError("min_matched_stars must be at least 3")
    if cfg.max_rms_error_rad <= 0.0:
        raise ValueError("max_rms_error_rad must be positive")


def normalize_vector(vec: Sequence[float]) -> Vec3:
    """Normalize a finite 3D vector to unit length."""
    if len(vec) != 3 or not all(math.isfinite(v) for v in vec):
        raise ValueError("Expected finite 3D vector")
    norm = math.sqrt(vec[0] * vec[0] + vec[1] * vec[1] + vec[2] * vec[2])
    if norm <= 1e-12:
        raise ValueError("Cannot normalize zero-length vector")
    return (vec[0] / norm, vec[1] / norm, vec[2] / norm)


def angular_distance_rad(u: Vec3, v: Vec3) -> float:
    """Return great-circle angle in [0, pi] between two unit vectors."""
    dot = max(-1.0, min(1.0, u[0] * v[0] + u[1] * v[1] + u[2] * v[2]))
    return math.acos(dot)
