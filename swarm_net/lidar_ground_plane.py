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
