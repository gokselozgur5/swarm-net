"""TDOA acoustic emergency beacon localizer for 2D and 3D swarm arrays."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Sequence

from .models import Vec3

DEFAULT_SPEED_OF_SOUND_MPS = 343.0


@dataclass(frozen=True)
class AcousticObservation:
    """Single acoustic arrival observation from a swarm receiver node."""

    node_id: str
    position: Vec3
    arrival_time_s: float
    snr_db: float = 20.0
    weight: float = 1.0


@dataclass(frozen=True)
class BeaconConfig:
    """Configuration for TDOA acoustic beacon localization and confidence."""

    speed_of_sound_mps: float = DEFAULT_SPEED_OF_SOUND_MPS
    min_snr_db: float = 3.0
    max_iterations: int = 50
    tolerance_m: float = 1e-5
    damping: float = 1e-4
    residual_scale_m: float = 1.0


@dataclass(frozen=True)
class BeaconEstimate:
    """Estimated beacon position, solver convergence status, and confidence."""

    position: Vec3
    is_3d: bool
    residual_rms_m: float
    confidence: float
    iterations: int
    converged: bool
    used_observations: int


def speed_of_sound_at_temp(temp_c: float = 20.0) -> float:
    """Return speed of sound in dry air (m/s) for a given temperature in Celsius."""
    if not math.isfinite(temp_c) or temp_c <= -273.15:
        raise ValueError("temp_c must be finite and above absolute zero")
    return 331.3 * math.sqrt(1.0 + temp_c / 273.15)


def validate_beacon_config(cfg: BeaconConfig) -> None:
    """Validate solver parameters, speed of sound, and confidence scaling."""
    vals = (cfg.speed_of_sound_mps, cfg.min_snr_db, cfg.tolerance_m, cfg.damping, cfg.residual_scale_m)
    if not all(math.isfinite(v) for v in vals):
        raise ValueError("beacon config floating-point values must be finite")
    if cfg.speed_of_sound_mps <= 0.0 or cfg.tolerance_m <= 0.0 or cfg.residual_scale_m <= 0.0:
        raise ValueError("speed_of_sound_mps, tolerance_m, and residual_scale_m must be positive")
    if cfg.damping < 0.0 or cfg.max_iterations < 1:
        raise ValueError("damping must be non-negative and max_iterations >= 1")
    if cfg.damping < 1e-9:
        raise ValueError("damping must be at least 1e-9")


def _is_valid_obs(obs: AcousticObservation) -> bool:
    p = obs.position
    nums = (p.x, p.y, p.z, obs.arrival_time_s, obs.snr_db, obs.weight)
    return all(math.isfinite(v) for v in nums) and obs.weight > 0.0


def filter_valid_observations(
    observations: Sequence[AcousticObservation],
    min_snr_db: float = 3.0,
) -> list[AcousticObservation]:
    """Filter finite, positive-weight observations meeting the minimum SNR threshold."""
    if not math.isfinite(min_snr_db):
        raise ValueError("min_snr_db must be finite")
    valid: list[AcousticObservation] = []
    for obs in observations:
        if not _is_valid_obs(obs):
            raise ValueError(f"observation from {obs.node_id!r} has non-finite or non-positive weight")
        if obs.snr_db >= min_snr_db:
            valid.append(obs)
    return valid


def compute_range_differences(
    observations: Sequence[AcousticObservation],
    speed_of_sound_mps: float = DEFAULT_SPEED_OF_SOUND_MPS,
) -> tuple[AcousticObservation, list[tuple[AcousticObservation, float]]]:
    """Compute speed-of-sound range differences relative to the highest-SNR node."""
    if not math.isfinite(speed_of_sound_mps) or speed_of_sound_mps <= 0.0:
        raise ValueError("speed_of_sound_mps must be finite and positive")
    if len(observations) < 2:
        raise ValueError("at least 2 observations are required for range differences")
    ref = max(observations, key=lambda o: (o.snr_db, -o.arrival_time_s))
    pairs = [
        (obs, speed_of_sound_mps * (obs.arrival_time_s - ref.arrival_time_s))
        for obs in observations
        if obs is not ref
    ]
    return ref, pairs


def _detect_is_3d(positions: Sequence[Vec3], force_2d: Optional[bool] = None) -> bool:
    if force_2d is not None:
        return not force_2d
    zs = [p.z for p in positions]
    return (max(zs) - min(zs)) > 1e-6


def _validate_geometry(positions: Sequence[Vec3], is_3d: bool) -> None:
    min_nodes = 4 if is_3d else 3
    if len(positions) < min_nodes:
        raise ValueError(f"at least {min_nodes} valid observations required for {'3D' if is_3d else '2D'} TDOA")
    p0 = positions[0]
    vecs = [(p.x - p0.x, p.y - p0.y, p.z - p0.z) for p in positions[1:]]
    if not is_3d:
        area = max(abs(a[0] * b[1] - a[1] * b[0]) for i, a in enumerate(vecs) for b in vecs[i + 1 :])
        if area <= 1e-9:
            raise ValueError("receiver geometry is collinear in 2D")
        return
    vol = max(
        abs(a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0]))
        for i, a in enumerate(vecs)
        for j, b in enumerate(vecs[i + 1 :], start=i + 1)
        for c in vecs[j + 1 :]
    )
    if vol <= 1e-9:
        raise ValueError("receiver geometry is coplanar or degenerate in 3D")


def _solve_linear_system(mat: list[list[float]], rhs: list[float]) -> Optional[list[float]]:
    """Solve a small dense linear system Ax = b via Gaussian elimination."""
    n = len(rhs)
    aug = [row[:] + [rhs[i]] for i, row in enumerate(mat)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(aug[r][col]))
        if abs(aug[piv][col]) < 1e-12:
            return None
        aug[col], aug[piv] = aug[piv], aug[col]
        inv = 1.0 / aug[col][col]
        for r in range(col + 1, n):
            factor = aug[r][col] * inv
            for c in range(col, n + 1):
                aug[r][c] -= factor * aug[col][c]
    sol = [0.0] * n
    for r in range(n - 1, -1, -1):
        acc = aug[r][n] - sum(aug[r][c] * sol[c] for c in range(r + 1, n))
        sol[r] = acc / aug[r][r]
    return sol


def _candidate_seeds(observations: Sequence[AcousticObservation], is_3d: bool = False) -> list[Vec3]:
    all_equal_weight = len({o.weight for o in observations}) == 1
    if all_equal_weight:
        n = float(len(observations))
        cx = sum(o.position.x for o in observations) / n
        cy = sum(o.position.y for o in observations) / n
        cz = sum(o.position.z for o in observations) / n
    else:
        w_sum = sum(o.weight for o in observations)
        cx = sum(o.position.x * o.weight for o in observations) / w_sum
        cy = sum(o.position.y * o.weight for o in observations) / w_sum
        cz = sum(o.position.z * o.weight for o in observations) / w_sum
    earliest = min(observations, key=lambda o: o.arrival_time_s).position
    dx, dy, dz = earliest.x - cx, earliest.y - cy, earliest.z - cz
    seeds = [Vec3(cx, cy, cz)] + [Vec3(cx + s * dx, cy + s * dy, cz + s * dz) for s in (0.1, 1.5, 3.0)]
    if is_3d:
        extent = max(
            math.sqrt((o.position.x - cx) ** 2 + (o.position.y - cy) ** 2 + (o.position.z - cz) ** 2)
            for o in observations
        )
        z_offset = max(extent, 1.0)
        seeds.extend(
            [
                Vec3(cx, cy, cz - z_offset),
                Vec3(cx, cy, cz + z_offset),
                Vec3(earliest.x, earliest.y, cz - z_offset),
                Vec3(earliest.x, earliest.y, cz + z_offset),
            ]
        )
    return seeds


def compute_localization_confidence(
    residual_rms_m: float,
    mean_snr_db: float,
    cfg: BeaconConfig,
) -> float:
    """Compute bounded [0, 1] confidence from residual fit and mean SNR."""
    if not (math.isfinite(residual_rms_m) and math.isfinite(mean_snr_db)):
        return 0.0
    fit_score = math.exp(-max(0.0, residual_rms_m) / cfg.residual_scale_m)
    snr_score = min(1.0, max(0.0, (mean_snr_db - cfg.min_snr_db) / 20.0 + 0.25))
    return max(0.0, min(1.0, fit_score * snr_score))


def _unit_delta(pos: Vec3, src: Vec3) -> tuple[float, float, float, float]:
    dx, dy, dz = pos.x - src.x, pos.y - src.y, pos.z - src.z
    dist = math.sqrt(dx * dx + dy * dy + dz * dz)
    if 0.0 < dist < 1e-9:
        raise ValueError("separation must be at least 1e-9")
    if dist < 1e-9:
        return 1e-9, 0.0, 0.0, 0.0
    return dist, dx / dist, dy / dist, dz / dist


def _build_normal_equations(
    pos: Vec3,
    ref: AcousticObservation,
    pairs: Sequence[tuple[AcousticObservation, float]],
    is_3d: bool,
) -> tuple[float, list[list[float]], list[float], float]:
    dim = 3 if is_3d else 2
    h_mat = [[0.0] * dim for _ in range(dim)]
    grad = [0.0] * dim
    cost = 0.0
    sq_err_sum = 0.0
    w_sum = 0.0
    d0, u0x, u0y, u0z = _unit_delta(pos, ref.position)
    all_equal_weight = len({ref.weight, *(obs.weight for obs, _ in pairs)}) == 1
    for obs, dr in pairs:
        di, uix, uiy, uiz = _unit_delta(pos, obs.position)
        res = (di - d0) - dr
        w = 1.0 if all_equal_weight else obs.weight
        jac = (uix - u0x, uiy - u0y, uiz - u0z)[:dim]
        cost += w * res * res
        sq_err_sum += w * res * res
        w_sum += w
        for r in range(dim):
            grad[r] += w * jac[r] * res
            for c in range(dim):
                h_mat[r][c] += w * jac[r] * jac[c]
    rms_m = math.sqrt(sq_err_sum / w_sum) if w_sum > 0.0 else 0.0
    return cost, h_mat, grad, rms_m


def _solve_from_seed(
    seed: Vec3, ref: AcousticObservation, pairs: Sequence[tuple[AcousticObservation, float]],
    is_3d: bool, cfg: BeaconConfig,
) -> tuple[Vec3, float, int, bool]:
    pos, lam, converged, iterations, rms_m = seed, cfg.damping, False, 0, 0.0
    for it in range(1, cfg.max_iterations + 1):
        iterations = it
        cost, h_mat, grad, rms_m = _build_normal_equations(pos, ref, pairs, is_3d)
        diag = max(lam, 1e-12)
        damped = [[v + (diag if r == c else 0.0) for c, v in enumerate(row)] for r, row in enumerate(h_mat)]
        delta = _solve_linear_system(damped, [-g for g in grad])
        if delta is None:
            lam = max(lam * 10.0, 1e-6)
            continue
        step = math.sqrt(sum(d * d for d in delta))
        cand = Vec3(pos.x + delta[0], pos.y + delta[1], pos.z + (delta[2] if is_3d else 0.0))
        cand_cost, _, _, cand_rms = _build_normal_equations(cand, ref, pairs, is_3d)
        if cand_cost <= cost:
            pos, rms_m, lam = cand, cand_rms, max(1e-9, lam * 0.5)
            if step <= cfg.tolerance_m:
                converged = True
                break
        else:
            lam = max(lam * 5.0, 1e-6)
            if lam > 1e12:
                break
    return pos, rms_m, iterations, converged


def localize_acoustic_beacon(
    observations: Sequence[AcousticObservation],
    cfg: BeaconConfig = BeaconConfig(),
    initial_guess: Optional[Vec3] = None,
    force_2d: Optional[bool] = None,
) -> BeaconEstimate:
    """Localize an acoustic beacon in 2D or 3D via damped Gauss-Newton TDOA."""
    validate_beacon_config(cfg)
    valid = filter_valid_observations(observations, cfg.min_snr_db)
    is_3d = _detect_is_3d([o.position for o in valid], force_2d=force_2d)
    _validate_geometry([o.position for o in valid], is_3d)
    ref, pairs = compute_range_differences(valid, cfg.speed_of_sound_mps)
    seeds = [initial_guess] if initial_guess is not None else _candidate_seeds(valid, is_3d)
    pos, rms_m, iterations, converged = min(
        (_solve_from_seed(s, ref, pairs, is_3d, cfg) for s in seeds),
        key=lambda res: (res[1], not res[3]),
    )
    mean_snr = sum(o.snr_db for o in valid) / len(valid)
    conf = compute_localization_confidence(rms_m, mean_snr, cfg)
    return BeaconEstimate(pos, is_3d, rms_m, conf, iterations, converged, len(valid))
