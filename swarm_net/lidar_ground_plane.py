"""Deterministic RANSAC LiDAR ground plane and safe landing estimator."""

from __future__ import annotations

from dataclasses import dataclass
import math
import random
from typing import Optional, Sequence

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


def fit_plane_three_points(p1: Vec3, p2: Vec3, p3: Vec3) -> Optional[PlaneModel]:
    """Fit an upward-oriented unit plane from three non-collinear points."""
    ux, uy, uz = p2.x - p1.x, p2.y - p1.y, p2.z - p1.z
    vx, vy, vz = p3.x - p1.x, p3.y - p1.y, p3.z - p1.z
    nx = uy * vz - uz * vy
    ny = uz * vx - ux * vz
    nz = ux * vy - uy * vx
    norm = math.sqrt(nx * nx + ny * ny + nz * nz)
    if norm < 1e-9:
        return None
    inv = 1.0 / norm
    nx, ny, nz = nx * inv, ny * inv, nz * inv
    if nz < 0.0:
        nx, ny, nz = -nx, -ny, -nz
    d = -(nx * p1.x + ny * p1.y + nz * p1.z)
    return PlaneModel(Vec3(nx, ny, nz), d)


def compute_inlier_metrics(
    plane: PlaneModel,
    points: Sequence[Vec3],
    threshold_m: float,
) -> tuple[list[int], float]:
    """Return inlier point indices and orthogonal RMS roughness in meters."""
    _require_finite(threshold_m, "threshold_m")
    if threshold_m <= 0.0:
        raise ValueError("threshold_m must be positive")
    indices: list[int] = []
    sq_sum = 0.0
    for idx, pt in enumerate(points):
        dist = plane.signed_distance(pt)
        if abs(dist) <= threshold_m:
            indices.append(idx)
            sq_sum += dist * dist
    if not indices:
        return [], math.inf
    return indices, math.sqrt(sq_sum / len(indices))
