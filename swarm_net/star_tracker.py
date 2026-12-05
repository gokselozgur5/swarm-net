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


def radec_to_unit_vector(ra_deg: float, dec_deg: float) -> Vec3:
    """Convert right ascension and declination in degrees to ECI unit vector."""
    if not (math.isfinite(ra_deg) and math.isfinite(dec_deg) and -90.0 <= dec_deg <= 90.0):
        raise ValueError("Require finite ra_deg and dec_deg in [-90, 90]")
    ra, dec = math.radians(ra_deg), math.radians(dec_deg)
    cos_dec = math.cos(dec)
    return (cos_dec * math.cos(ra), cos_dec * math.sin(ra), math.sin(dec))


def quaternion_to_matrix(quat: Quat) -> Mat3:
    """Convert unit quaternion (w, x, y, z) to a 3x3 proper rotation matrix."""
    w, x, y, z = quat
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return (
        (1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)),
        (2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)),
        (2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)),
    )


def rotate_vector(rot: Mat3, vec: Vec3) -> Vec3:
    """Apply a 3x3 rotation matrix to a 3D vector."""
    return (
        rot[0][0] * vec[0] + rot[0][1] * vec[1] + rot[0][2] * vec[2],
        rot[1][0] * vec[0] + rot[1][1] * vec[1] + rot[1][2] * vec[2],
        rot[2][0] * vec[0] + rot[2][1] * vec[1] + rot[2][2] * vec[2],
    )


def _jacobi_largest_eigenvector_4x4(mat: list[list[float]]) -> Quat:
    """Return unit eigenvector for the largest eigenvalue of a 4x4 symmetric matrix."""
    a = [row[:] for row in mat]
    v = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
    for _ in range(25):
        for p in range(3):
            for q in range(p + 1, 4):
                apq = a[p][q]
                if abs(apq) < 1e-13:
                    continue
                tau = (a[q][q] - a[p][p]) / (2.0 * apq)
                t = math.copysign(1.0 / (abs(tau) + math.sqrt(1.0 + tau * tau)), tau)
                c = 1.0 / math.sqrt(1.0 + t * t)
                s = t * c
                a[p][p] -= t * apq
                a[q][q] += t * apq
                a[p][q] = a[q][p] = 0.0
                for r in range(4):
                    if r != p and r != q:
                        arp, arq = a[r][p], a[r][q]
                        a[r][p] = a[p][r] = c * arp - s * arq
                        a[r][q] = a[q][r] = s * arp + c * arq
                    vrp, vrq = v[r][p], v[r][q]
                    v[r][p], v[r][q] = c * vrp - s * vrq, s * vrp + c * vrq
    best = max(range(4), key=lambda i: a[i][i])
    q_raw = (v[0][best], v[1][best], v[2][best], v[3][best])
    norm = math.sqrt(sum(x * x for x in q_raw))
    sign = -1.0 if q_raw[0] < 0.0 else 1.0
    return (sign * q_raw[0] / norm, sign * q_raw[1] / norm, sign * q_raw[2] / norm, sign * q_raw[3] / norm)


def solve_wahba_davenport(
    body_vectors: Sequence[Vec3],
    inertial_vectors: Sequence[Vec3],
    weights: Sequence[float] | None = None,
) -> tuple[Mat3, Quat]:
    """Estimate proper body-from-inertial rotation via Davenport q-method."""
    n = len(body_vectors)
    if n < 2 or n != len(inertial_vectors):
        raise ValueError("Require at least 2 paired body and inertial vectors")
    w_seq = [1.0] * n if weights is None else list(weights)
    if len(w_seq) != n or any(not math.isfinite(w) or w <= 0.0 for w in w_seq):
        raise ValueError("Weights must match vector count and be positive finite")
    b_mat = [[0.0, 0.0, 0.0] for _ in range(3)]
    for b_vec, r_vec, w in zip(body_vectors, inertial_vectors, w_seq):
        bn, rn = normalize_vector(b_vec), normalize_vector(r_vec)
        for i in range(3):
            for j in range(3):
                b_mat[i][j] += w * bn[i] * rn[j]
    sigma = b_mat[0][0] + b_mat[1][1] + b_mat[2][2]
    z = (b_mat[2][1] - b_mat[1][2], b_mat[0][2] - b_mat[2][0], b_mat[1][0] - b_mat[0][1])
    k_mat = [
        [sigma, z[0], z[1], z[2]],
        [z[0], 2.0 * b_mat[0][0] - sigma, b_mat[0][1] + b_mat[1][0], b_mat[0][2] + b_mat[2][0]],
        [z[1], b_mat[1][0] + b_mat[0][1], 2.0 * b_mat[1][1] - sigma, b_mat[1][2] + b_mat[2][1]],
        [z[2], b_mat[2][0] + b_mat[0][2], b_mat[2][1] + b_mat[1][2], 2.0 * b_mat[2][2] - sigma],
    ]
    quat = _jacobi_largest_eigenvector_4x4(k_mat)
    return quaternion_to_matrix(quat), quat
