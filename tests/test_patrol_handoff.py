"""Unit tests for patrol_handoff."""

import pytest

from swarm_net.patrol_handoff import HandoffInput, patrol_handoff
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


def _cfg() -> SectorScorerConfig:
    return SectorScorerConfig(staleness_weight=2.0, priority_weight=10.0, distance_penalty=0.5)


def _here(tx: float, radius: float) -> HandoffInput:
    return HandoffInput(x_m=0.0, y_m=0.0, target_x_m=tx, target_y_m=0.0, radius_m=radius)


def _next() -> SectorCandidate:
    return SectorCandidate(sector_id=2, age_s=10.0, priority=10.0, distance_m=1.0)


def test_outside_does_not_switch() -> None:
    out = patrol_handoff(_here(10.0, 1.0), _cfg(), [_next()])
    assert out.switch is False
    assert out.sector_id is None


def test_capture_picks_the_scored_sector() -> None:
    out = patrol_handoff(_here(3.0, 4.0), _cfg(), [_next()])
    assert out.switch is True
    assert out.sector_id == 2
    assert out.score == pytest.approx(119.5, abs=1e-12)


def test_capture_with_no_candidate_stays() -> None:
    out = patrol_handoff(_here(3.0, 4.0), _cfg(), [])
    assert out.switch is False
