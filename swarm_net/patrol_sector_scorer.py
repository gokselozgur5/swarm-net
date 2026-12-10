from dataclasses import dataclass
import math
from typing import Optional, Sequence


@dataclass(frozen=True)
class SectorScorerConfig:
    staleness_weight: float
    priority_weight: float
    distance_penalty: float


@dataclass(frozen=True)
class SectorCandidate:
    sector_id: int
    age_s: float
    priority: float
    distance_m: float


@dataclass(frozen=True)
class ScoredSector:
    sector_id: int
    score: float


def _validate_non_neg(value: float, name: str) -> None:
    if not math.isfinite(value) or value < 0.0:
        raise ValueError(f"{name} must be finite and >= 0.0, got {value}")


def select_best(
    config: SectorScorerConfig,
    candidates: Sequence[SectorCandidate],
) -> Optional[ScoredSector]:
    _validate_non_neg(config.staleness_weight, "staleness_weight")
    _validate_non_neg(config.priority_weight, "priority_weight")
    _validate_non_neg(config.distance_penalty, "distance_penalty")
    if not candidates:
        return None
    best: Optional[ScoredSector] = None
    for c in candidates:
        _validate_non_neg(c.age_s, "age_s")
        _validate_non_neg(c.priority, "priority")
        _validate_non_neg(c.distance_m, "distance_m")
        score = (
            config.staleness_weight * c.age_s
            + config.priority_weight * c.priority
            - config.distance_penalty * c.distance_m
        )
        if best is None or score > best.score or (score == best.score and c.sector_id < best.sector_id):
            best = ScoredSector(sector_id=c.sector_id, score=score)
    return best
