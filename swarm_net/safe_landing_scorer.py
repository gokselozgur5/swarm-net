"""Landing-zone suitability scorer combining slope, roughness, clearance, and distance."""

from dataclasses import dataclass
import math
from typing import Iterable, Optional


@dataclass(frozen=True)
class LandingZoneCandidate:
    id: int
    slope_deg: float
    roughness_m: float
    clearance_m: float
    distance_m: float


@dataclass(frozen=True)
class LandingScorerConfig:
    max_slope_deg: float = 15.0
    max_roughness_m: float = 0.3
    min_clearance_m: float = 2.0
    max_distance_m: float = 500.0
    slope_weight: float = 0.35
    roughness_weight: float = 0.25
    clearance_weight: float = 0.25
    distance_weight: float = 0.15


@dataclass(frozen=True)
class LandingScore:
    id: int
    score: float
    feasible: bool


def _validate_non_negative(val: float, name: str) -> None:
    if not math.isfinite(val) or val < 0.0:
        raise ValueError(f"{name} must be finite and non-negative")


def _validate_positive(val: float, name: str) -> None:
    if not math.isfinite(val) or val <= 0.0:
        raise ValueError(f"{name} must be finite and positive")


def _clamp01(val: float) -> float:
    return max(0.0, min(1.0, val))


def score_candidate(
    candidate: LandingZoneCandidate,
    cfg: LandingScorerConfig = LandingScorerConfig(),
) -> LandingScore:
    _validate_positive(cfg.max_slope_deg, "max_slope_deg")
    _validate_positive(cfg.max_roughness_m, "max_roughness_m")
    _validate_non_negative(cfg.min_clearance_m, "min_clearance_m")
    _validate_positive(cfg.max_distance_m, "max_distance_m")
    weight_sum = (
        cfg.slope_weight + cfg.roughness_weight + cfg.clearance_weight + cfg.distance_weight
    )
    _validate_positive(weight_sum, "weight_sum")

    _validate_non_negative(candidate.slope_deg, "slope_deg")
    _validate_non_negative(candidate.roughness_m, "roughness_m")
    _validate_non_negative(candidate.clearance_m, "clearance_m")
    _validate_non_negative(candidate.distance_m, "distance_m")

    feasible = (
        candidate.slope_deg <= cfg.max_slope_deg
        and candidate.roughness_m <= cfg.max_roughness_m
        and candidate.clearance_m >= cfg.min_clearance_m
    )
    if not feasible:
        return LandingScore(id=candidate.id, score=0.0, feasible=False)

    if cfg.min_clearance_m * 2.0 < 1.0:
        raise ValueError("min_clearance_m must be at least 0.5")

    slope_score = _clamp01(1.0 - candidate.slope_deg / cfg.max_slope_deg)
    rough_score = _clamp01(1.0 - candidate.roughness_m / cfg.max_roughness_m)
    clear_score = _clamp01(candidate.clearance_m / max(cfg.min_clearance_m * 2.0, 1.0))
    dist_score = _clamp01(1.0 - candidate.distance_m / cfg.max_distance_m)

    raw = (
        cfg.slope_weight * slope_score
        + cfg.roughness_weight * rough_score
        + cfg.clearance_weight * clear_score
        + cfg.distance_weight * dist_score
    )
    return LandingScore(id=candidate.id, score=raw / weight_sum, feasible=True)


def select_best_zone(
    candidates: Iterable[LandingZoneCandidate],
    cfg: LandingScorerConfig = LandingScorerConfig(),
) -> Optional[LandingScore]:
    items = list(candidates)
    if not items:
        raise ValueError("candidates must not be empty")
    best: Optional[LandingScore] = None
    for c in items:
        s = score_candidate(c, cfg)
        if s.feasible and (best is None or s.score > best.score):
            best = s
    return best
