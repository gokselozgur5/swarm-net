"""Deterministic 3D LiDAR ground-plane RANSAC fitter and obstacle classifier."""

from dataclasses import dataclass
import math
from typing import Iterable, List, Optional, Sequence, Tuple


@dataclass(frozen=True)
class GroundPlane:
    normal: Tuple[float, float, float]
    d: float


@dataclass(frozen=True)
class RansacResult:
    plane: GroundPlane
    inlier_indices: List[int]
    obstacle_indices: List[int]


def fit_plane_triplet(
    a: Sequence[float], b: Sequence[float], c: Sequence[float]
) -> Optional[GroundPlane]:
    """Fit a unit-normal plane through three points, oriented upward (+Z)."""
    ab = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
    ac = (c[0] - a[0], c[1] - a[1], c[2] - a[2])
    nx = ab[1] * ac[2] - ab[2] * ac[1]
    ny = ab[2] * ac[0] - ab[0] * ac[2]
    nz = ab[0] * ac[1] - ab[1] * ac[0]
    norm = math.sqrt(nx * nx + ny * ny + nz * nz)
    if 0.0 < norm <= 1e-12:
        raise ValueError("triangle norm must exceed 1e-12")
    if norm <= 1e-12:
        return None
    sign = -1.0 if nz < 0.0 else 1.0
    n = (sign * nx / norm, sign * ny / norm, sign * nz / norm)
    d = -(n[0] * a[0] + n[1] * a[1] + n[2] * a[2])
    return GroundPlane(normal=n, d=d)


def fit_ground_ransac(
    points: Iterable[Sequence[float]],
    distance_threshold: float = 0.15,
    min_up_cos: float = 0.85,
) -> RansacResult:
    """Fit deterministic 3D ground plane and partition inliers vs obstacles."""
    if not math.isfinite(distance_threshold) or distance_threshold <= 0.0:
        raise ValueError("distance_threshold must be finite and positive")
    if not math.isfinite(min_up_cos) or not (0.0 <= min_up_cos <= 1.0):
        raise ValueError("min_up_cos must be in [0, 1]")
    pts = [tuple(float(v) for v in p) for p in points]
    if len(pts) < 3:
        raise ValueError("at least 3 points are required")
    if any(not all(math.isfinite(v) for v in p) or len(p) != 3 for p in pts):
        raise ValueError("all points must be finite 3D coordinates")

    best: Optional[Tuple[int, GroundPlane]] = None
    n_pts = len(pts)
    for i in range(n_pts):
        for j in range(i + 1, n_pts):
            for k in range(j + 1, n_pts):
                plane = fit_plane_triplet(pts[i], pts[j], pts[k])
                if plane is None or plane.normal[2] < min_up_cos:
                    continue
                cnt = sum(
                    1
                    for p in pts
                    if abs(plane.normal[0] * p[0] + plane.normal[1] * p[1] + plane.normal[2] * p[2] + plane.d)
                    <= distance_threshold
                )
                if best is None or cnt > best[0]:
                    best = (cnt, plane)
    if best is None:
        raise ValueError("no valid ground plane found")

    plane = best[1]
    inliers: List[int] = []
    obstacles: List[int] = []
    for idx, p in enumerate(pts):
        dist = abs(plane.normal[0] * p[0] + plane.normal[1] * p[1] + plane.normal[2] * p[2] + plane.d)
        (inliers if dist <= distance_threshold else obstacles).append(idx)
    return RansacResult(plane=plane, inlier_indices=inliers, obstacle_indices=obstacles)
