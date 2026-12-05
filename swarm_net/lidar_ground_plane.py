"""Deterministic RANSAC LiDAR ground plane and safe landing estimator."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

from swarm_net.models import Vec3


@dataclass(frozen=True)
class PlaneModel:
    """Upward-oriented unit plane equation dot(normal, p) + d = 0."""

    normal: Vec3
    d: float

    def signed_distance(self, point: Vec3) -> float:
        """Return signed orthogonal distance from point to plane."""
        n = self.normal
        return n.x * point.x + n.y * point.y + n.z * point.z + self.d

    def tilt_deg(self) -> float:
        """Return angle in degrees between upward plane normal and +Z."""
        clamped = max(-1.0, min(1.0, self.normal.z))
        return math.degrees(math.acos(clamped))


@dataclass(frozen=True)
class GroundPlaneEstimate:
    """Estimated ground plane, roughness metrics, and landing verdict."""

    plane: PlaneModel
    tilt_deg: float
    roughness_rms_m: float
    inlier_count: int
    total_points: int
    inlier_ratio: float
    safe_to_land: bool
    rejection_reason: str = ""


def _require_finite(value: float, name: str) -> None:
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")


@dataclass(frozen=True)
class LandingThresholds:
    """RANSAC and touchdown safety limits for landing site checks."""

    inlier_distance_m: float = 0.08
    max_tilt_deg: float = 12.0
    max_roughness_m: float = 0.05
    min_inlier_count: int = 12
    min_inlier_ratio: float = 0.55
    max_iterations: int = 120
    seed: int = 42

    def __post_init__(self) -> None:
        _require_finite(self.inlier_distance_m, "inlier_distance_m")
        if self.inlier_distance_m <= 0.0:
            raise ValueError("inlier_distance_m must be positive")
        _require_finite(self.max_tilt_deg, "max_tilt_deg")
        if not (0.0 <= self.max_tilt_deg <= 90.0):
            raise ValueError("max_tilt_deg must be in [0, 90]")
        _require_finite(self.max_roughness_m, "max_roughness_m")
        if self.max_roughness_m < 0.0:
            raise ValueError("max_roughness_m must be non-negative")
        if self.min_inlier_count < 3 or self.max_iterations < 1:
            raise ValueError("min_inlier_count >= 3 and max_iterations >= 1 required")
        _require_finite(self.min_inlier_ratio, "min_inlier_ratio")
        if not (0.0 < self.min_inlier_ratio <= 1.0):
            raise ValueError("min_inlier_ratio must be in (0, 1]")


def _validate_points(points: Sequence[Vec3]) -> list[Vec3]:
    """Validate point cloud size and coordinate finiteness."""
    pts = list(points)
    if len(pts) < 3:
        raise ValueError("at least 3 points are required to fit a plane")
    for idx, p in enumerate(pts):
        _require_finite(p.x, f"points[{idx}].x")
        _require_finite(p.y, f"points[{idx}].y")
        _require_finite(p.z, f"points[{idx}].z")
    return pts
