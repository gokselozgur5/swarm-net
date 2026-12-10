import math
import pytest

from swarm_net.patrol_sector_scorer import (
    ScoredSector,
    SectorCandidate,
    SectorScorerConfig,
    select_best,
)


def _cfg() -> SectorScorerConfig:
    return SectorScorerConfig(staleness_weight=2.0, priority_weight=10.0, distance_penalty=0.5)


def test_rejects_invalid_inputs() -> None:
    with pytest.raises(ValueError):
        select_best(SectorScorerConfig(staleness_weight=math.nan, priority_weight=1.0, distance_penalty=0.5), [])
    with pytest.raises(ValueError):
        select_best(SectorScorerConfig(staleness_weight=1.0, priority_weight=1.0, distance_penalty=-0.1), [])
    with pytest.raises(ValueError):
        select_best(_cfg(), [SectorCandidate(sector_id=1, age_s=math.inf, priority=1.0, distance_m=1.0)])
    with pytest.raises(ValueError):
        select_best(_cfg(), [SectorCandidate(sector_id=2, age_s=1.0, priority=1.0, distance_m=-5.0)])


def test_empty_candidates_returns_none() -> None:
    assert select_best(_cfg(), []) is None


def test_higher_staleness_priority_beats_closer_low_priority() -> None:
    near_low = SectorCandidate(sector_id=1, age_s=5.0, priority=1.0, distance_m=10.0)
    stale_high = SectorCandidate(sector_id=2, age_s=30.0, priority=5.0, distance_m=50.0)
    best = select_best(_cfg(), [near_low, stale_high])
    assert best == ScoredSector(sector_id=2, score=85.0)


def test_tie_breaks_by_smallest_sector_id() -> None:
    a = SectorCandidate(sector_id=7, age_s=10.0, priority=2.0, distance_m=4.0)
    b = SectorCandidate(sector_id=3, age_s=10.0, priority=2.0, distance_m=4.0)
    best = select_best(_cfg(), [a, b])
    assert best is not None and best.sector_id == 3
