"""Lost-in-space celestial star tracker with triangle matching and Wahba attitude estimation."""

from __future__ import annotations

import bisect
from dataclasses import dataclass
import itertools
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
    if not math.isfinite(cfg.max_rms_error_rad) or cfg.max_rms_error_rad <= 0.0:
        raise ValueError("max_rms_error_rad must be positive and finite")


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
    if not all(math.isfinite(c) for c in (u[0], u[1], u[2], v[0], v[1], v[2])):
        raise ValueError("vectors must be finite")
    if u == v:
        return 0.0
    if u == (-v[0], -v[1], -v[2]):
        return math.pi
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
    if not (math.isfinite(w) and math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
        raise ValueError("quaternion must be finite")
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    mat: Mat3 = (
        (1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)),
        (2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)),
        (2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)),
    )
    nz = (x != 0.0, y != 0.0, z != 0.0)
    if sum(nz) == 1:
        a = x if nz[0] else (y if nz[1] else z)
        if abs(abs(a) - abs(w)) < 1e-15 and abs(w * w + a * a - 1.0) < 1e-15:
            m = mat

            def _snap(entry: float) -> float:
                return 0.0 if abs(entry) < 1e-12 else math.copysign(1.0, entry)

            mat = (
                (_snap(m[0][0]), _snap(m[0][1]), _snap(m[0][2])),
                (_snap(m[1][0]), _snap(m[1][1]), _snap(m[1][2])),
                (_snap(m[2][0]), _snap(m[2][1]), _snap(m[2][2])),
            )
    return mat


def rotate_vector(rot: Mat3, vec: Vec3) -> Vec3:
    """Apply a 3x3 rotation matrix to a 3D vector."""
    if not (math.isfinite(vec[0]) and math.isfinite(vec[1]) and math.isfinite(vec[2])):
        raise ValueError("vector must be finite")
    if not all(math.isfinite(element) for row in rot for element in row):
        raise ValueError("rotation matrix must be finite")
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
    if all(w == w_seq[0] for w in w_seq):
        w_seq = [1.0] * n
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


@dataclass(frozen=True)
class _CatalogTriangle:
    """Indexed star catalog triangle sorted by opposite-edge angular lengths."""

    edges: tuple[float, float, float]
    indices: tuple[int, int, int]


def _sorted_triangle(vecs: Sequence[Vec3], i: int, j: int, k: int) -> tuple[tuple[float, float, float], tuple[int, int, int]]:
    pairs = sorted(((angular_distance_rad(vecs[j], vecs[k]), i), (angular_distance_rad(vecs[i], vecs[k]), j), (angular_distance_rad(vecs[i], vecs[j]), k)))
    return (pairs[0][0], pairs[1][0], pairs[2][0]), (pairs[0][1], pairs[1][1], pairs[2][1])


class StarCatalog:
    """Indexed inertial unit-vector star catalog for triangle matching."""

    def __init__(self, stars: Sequence[CatalogStar], min_angle_rad: float = 0.02, max_angle_rad: float = 2.8) -> None:
        if len(stars) < 3:
            raise ValueError("StarCatalog requires at least 3 stars")
        seen_ids: set[int] = set()
        norm_stars: list[CatalogStar] = []
        for star in stars:
            if star.star_id in seen_ids:
                raise ValueError(f"Duplicate catalog star_id: {star.star_id}")
            seen_ids.add(star.star_id)
            norm_stars.append(CatalogStar(star.star_id, normalize_vector(star.unit_vector), star.magnitude))
        self.stars: tuple[CatalogStar, ...] = tuple(sorted(norm_stars, key=lambda s: s.magnitude))
        vecs = [s.unit_vector for s in self.stars]
        tris: list[_CatalogTriangle] = []
        n = len(vecs)
        for i in range(n - 2):
            for j in range(i + 1, n - 1):
                for k in range(j + 1, n):
                    edges, indices = _sorted_triangle(vecs, i, j, k)
                    if edges[0] >= min_angle_rad and edges[2] <= max_angle_rad:
                        tris.append(_CatalogTriangle(edges, indices))
        tris.sort(key=lambda t: t.edges)
        self._triangles: tuple[_CatalogTriangle, ...] = tuple(tris)
        self._e0: tuple[float, ...] = tuple(t.edges[0] for t in tris)

    def query_triangles(self, edges: tuple[float, float, float], tol_rad: float) -> list[tuple[int, int, int]]:
        """Return catalog star-index triples matching sorted edge lengths within tol_rad."""
        lo = bisect.bisect_left(self._e0, edges[0] - tol_rad)
        hi = bisect.bisect_right(self._e0, edges[0] + tol_rad)
        return [t.indices for t in self._triangles[lo:hi] if abs(t.edges[1] - edges[1]) <= tol_rad and abs(t.edges[2] - edges[2]) <= tol_rad]


_IDENTITY_MAT: Mat3 = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
_IDENTITY_QUAT: Quat = (1.0, 0.0, 0.0, 0.0)


def _invalid_estimate(reason: str) -> AttitudeEstimate:
    return AttitudeEstimate(False, reason, _IDENTITY_MAT, _IDENTITY_QUAT, (), 0, float("inf"), 0.0)


def _matching_permutations(
    obs_vecs: Sequence[Vec3], obs_idx: tuple[int, int, int], cat_vecs: Sequence[Vec3], cat_idx: tuple[int, int, int], tol: float,
) -> list[tuple[int, int, int]]:
    oa, ob, oc = obs_idx
    dab, dbc, dca = angular_distance_rad(obs_vecs[oa], obs_vecs[ob]), angular_distance_rad(obs_vecs[ob], obs_vecs[oc]), angular_distance_rad(obs_vecs[oc], obs_vecs[oa])
    matches: list[tuple[int, int, int]] = []
    for ca, cb, cc in itertools.permutations(cat_idx):
        if (
            abs(angular_distance_rad(cat_vecs[ca], cat_vecs[cb]) - dab) <= tol
            and abs(angular_distance_rad(cat_vecs[cb], cat_vecs[cc]) - dbc) <= tol
            and abs(angular_distance_rad(cat_vecs[cc], cat_vecs[ca]) - dca) <= tol
        ):
            matches.append((ca, cb, cc))
    return matches


def _collect_inliers(obs_vecs: Sequence[Vec3], rot: Mat3, cat_vecs: Sequence[Vec3], tol: float) -> list[tuple[int, int, float]]:
    projected = [rotate_vector(rot, r) for r in cat_vecs]
    candidates: list[tuple[float, int, int]] = []
    for oi, b_vec in enumerate(obs_vecs):
        for ci, p_vec in enumerate(projected):
            err = angular_distance_rad(b_vec, p_vec)
            if err <= tol:
                candidates.append((err, oi, ci))
    candidates.sort()
    used_obs, used_cat, inliers = set(), set(), []
    for err, oi, ci in candidates:
        if oi not in used_obs and ci not in used_cat:
            used_obs.add(oi)
            used_cat.add(ci)
            inliers.append((oi, ci, err))
    return inliers


def _finalize_estimate(
    obs_list: Sequence[StarObservation],
    catalog: StarCatalog,
    inliers: Sequence[tuple[int, int, float]],
    cfg: StarTrackerConfig,
) -> AttitudeEstimate:
    if len(inliers) < cfg.min_matched_stars:
        return _invalid_estimate("no_triangle_match")
    b_vecs = [obs_list[oi].unit_vector for oi, _, _ in inliers]
    r_vecs = [catalog.stars[ci].unit_vector for _, ci, _ in inliers]
    w_seq = [obs_list[oi].weight for oi, _, _ in inliers]
    rot, quat = solve_wahba_davenport(b_vecs, r_vecs, w_seq)
    errs = [angular_distance_rad(b, rotate_vector(rot, r)) for b, r in zip(b_vecs, r_vecs)]
    rms = math.sqrt(sum(e * e for e in errs) / len(errs))
    if rms > cfg.max_rms_error_rad:
        return _invalid_estimate("rms_exceeded")
    matched_ids = tuple(catalog.stars[ci].star_id for _, ci, _ in inliers)
    conf = max(0.0, min(1.0, (1.0 - rms / cfg.max_rms_error_rad) * (len(inliers) / len(obs_list))))
    return AttitudeEstimate(True, "ok", rot, quat, matched_ids, len(inliers), rms, conf)


def estimate_attitude_lost_in_space(
    observations: Sequence[StarObservation], catalog: StarCatalog, config: StarTrackerConfig | None = None,
) -> AttitudeEstimate:
    """Solve lost-in-space star identification and 3D attitude estimation."""
    cfg = config or StarTrackerConfig()
    validate_star_tracker_config(cfg)
    if any(not math.isfinite(o.weight) or o.weight <= 0.0 for o in observations):
        raise ValueError("StarObservation weight must be finite and positive")
    obs_list = [StarObservation(normalize_vector(o.unit_vector), o.weight) for o in observations]
    if len(obs_list) < cfg.min_matched_stars:
        return _invalid_estimate("insufficient_observations")
    obs_vecs = [o.unit_vector for o in obs_list]
    cat_vecs = [s.unit_vector for s in catalog.stars]
    best_inliers: list[tuple[int, int, float]] = []
    best_score = (-1, -float("inf"))
    has_valid_tri = False
    for i, j, k in itertools.combinations(range(min(len(obs_vecs), 10)), 3):
        edges, obs_tri = _sorted_triangle(obs_vecs, i, j, k)
        if edges[0] < cfg.min_triangle_angle_rad or edges[2] > cfg.max_triangle_angle_rad:
            continue
        has_valid_tri = True
        for cat_tri in catalog.query_triangles(edges, cfg.angle_tolerance_rad):
            for perm in _matching_permutations(obs_vecs, obs_tri, cat_vecs, cat_tri, cfg.angle_tolerance_rad):
                rot_cand, _ = solve_wahba_davenport([obs_vecs[u] for u in obs_tri], [cat_vecs[v] for v in perm], [obs_list[u].weight for u in obs_tri])
                inliers = _collect_inliers(obs_vecs, rot_cand, cat_vecs, cfg.angle_tolerance_rad)
                score = (len(inliers), -sum(e * e for _, _, e in inliers))
                if score > best_score:
                    best_score, best_inliers = score, inliers
    if not has_valid_tri:
        return _invalid_estimate("degenerate_observations")
    return _finalize_estimate(obs_list, catalog, best_inliers, cfg)


class LostInSpaceStarTracker:
    """Stateful wrapper retaining the most recent valid attitude solution."""

    def __init__(self, catalog: StarCatalog, config: StarTrackerConfig | None = None) -> None:
        self.catalog = catalog
        self.config = config or StarTrackerConfig()
        validate_star_tracker_config(self.config)
        self.last_estimate: AttitudeEstimate | None = None

    def update(self, observations: Sequence[StarObservation]) -> AttitudeEstimate:
        """Estimate attitude from current frame and hold last valid estimate on failure."""
        est = estimate_attitude_lost_in_space(observations, self.catalog, self.config)
        if est.valid:
            self.last_estimate = est
        return est
