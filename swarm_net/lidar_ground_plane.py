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
        if not math.isfinite(self.normal.z):
            raise ValueError("plane normal z must be finite")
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
    if 0.0 < norm < 1e-9:
        raise ValueError("plane normal must be at least 1e-9")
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
    dists: list[float] = []
    for idx, pt in enumerate(points):
        dist = plane.signed_distance(pt)
        if abs(dist) <= threshold_m:
            indices.append(idx)
            dists.append(dist)
    if not dists:
        return [], math.inf
    if min(abs(d) for d in dists) == max(abs(d) for d in dists):
        rms = abs(dists[0])
    else:
        rms = math.sqrt(sum(d * d for d in dists) / len(dists))
    return indices, rms


def _smallest_eigenvector_3x3(cov: list[list[float]]) -> Vec3:
    """Return unit eigenvector corresponding to smallest eigenvalue of 3x3 matrix."""
    v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    for _ in range(15):
        for p, q in ((0, 1), (0, 2), (1, 2)):
            apq = cov[p][q]
            if abs(apq) < 1e-12:
                continue
            tau = (cov[q][q] - cov[p][p]) / (2.0 * apq)
            t = math.copysign(1.0 / (abs(tau) + math.sqrt(1.0 + tau * tau)), tau)
            c = 1.0 / math.sqrt(1.0 + t * t)
            s = t * c
            cov[p][p] -= t * apq
            cov[q][q] += t * apq
            cov[p][q] = cov[q][p] = 0.0
            for r in range(3):
                if r not in (p, q):
                    arp, arq = cov[r][p], cov[r][q]
                    cov[r][p] = cov[p][r] = c * arp - s * arq
                    cov[r][q] = cov[q][r] = s * arp + c * arq
                vrp, vrq = v[r][p], v[r][q]
                v[r][p], v[r][q] = c * vrp - s * vrq, s * vrp + c * vrq
    idx = min(range(3), key=lambda k: cov[k][k])
    return Vec3(v[0][idx], v[1][idx], v[2][idx])


def refine_plane_inliers(points: Sequence[Vec3]) -> Optional[PlaneModel]:
    """Refine an upward unit plane over inliers via total least squares."""
    n = len(points)
    if n < 3:
        return None
    cx = sum(p.x for p in points) / n
    xs = [p.x for p in points]
    if min(xs) == max(xs):
        cx = min(xs)
    cy = sum(p.y for p in points) / n
    ys = [p.y for p in points]
    if min(ys) == max(ys):
        cy = min(ys)
    cz = sum(p.z for p in points) / n
    zs = [p.z for p in points]
    if min(zs) == max(zs):
        cz = min(zs)
    cov = [[0.0, 0.0, 0.0] for _ in range(3)]
    for p in points:
        dx, dy, dz = p.x - cx, p.y - cy, p.z - cz
        vals = (dx, dy, dz)
        for i in range(3):
            for j in range(3):
                cov[i][j] += vals[i] * vals[j]
    vec = _smallest_eigenvector_3x3(cov)
    nx, ny, nz = (vec.x, vec.y, vec.z) if vec.z >= 0.0 else (-vec.x, -vec.y, -vec.z)
    d = -(nx * cx + ny * cy + nz * cz)
    return PlaneModel(Vec3(nx, ny, nz), d)


def evaluate_landing_site(
    plane: PlaneModel,
    inlier_count: int,
    total_points: int,
    roughness_rms_m: float,
    thresholds: LandingThresholds,
) -> GroundPlaneEstimate:
    """Assess safe touchdown feasibility from plane tilt, roughness, and support."""
    tilt = plane.tilt_deg()
    if not math.isfinite(inlier_count):
        raise ValueError("inlier_count must be finite")
    ratio = inlier_count / total_points if total_points > 0 else 0.0
    reason = ""
    if inlier_count < thresholds.min_inlier_count or ratio < thresholds.min_inlier_ratio:
        reason = "insufficient_inliers"
    elif tilt > thresholds.max_tilt_deg:
        reason = "excessive_tilt"
    elif not math.isfinite(roughness_rms_m):
        raise ValueError("roughness_rms_m must be finite")
    elif roughness_rms_m > thresholds.max_roughness_m:
        reason = "excessive_roughness"
    return GroundPlaneEstimate(
        plane=plane,
        tilt_deg=tilt,
        roughness_rms_m=roughness_rms_m,
        inlier_count=inlier_count,
        total_points=total_points,
        inlier_ratio=ratio,
        safe_to_land=(reason == ""),
        rejection_reason=reason,
    )


def estimate_ground_plane(
    points: Sequence[Vec3],
    thresholds: LandingThresholds = LandingThresholds(),
) -> GroundPlaneEstimate:
    """Estimate dominant ground plane via deterministic RANSAC and score landing safety."""
    pts = _validate_points(points)
    rng = random.Random(thresholds.seed)
    best_plane: Optional[PlaneModel] = None
    best_score = (-1, -math.inf)
    for _ in range(thresholds.max_iterations):
        i, j, k = rng.sample(range(len(pts)), 3)
        cand = fit_plane_three_points(pts[i], pts[j], pts[k])
        if cand is None:
            continue
        inliers, rms = compute_inlier_metrics(cand, pts, thresholds.inlier_distance_m)
        score = (len(inliers), -rms)
        if score > best_score:
            best_score, best_plane = score, cand
    if best_plane is None:
        raise ValueError("failed to fit non-degenerate plane from point cloud")
    inliers, rms = compute_inlier_metrics(best_plane, pts, thresholds.inlier_distance_m)
    refined = refine_plane_inliers([pts[idx] for idx in inliers])
    if refined is not None:
        r_inliers, r_rms = compute_inlier_metrics(refined, pts, thresholds.inlier_distance_m)
        if (len(r_inliers), -r_rms) >= (len(inliers), -rms):
            best_plane, inliers, rms = refined, r_inliers, r_rms
    return evaluate_landing_site(best_plane, len(inliers), len(pts), rms, thresholds)
