"""Parity tests for a handoff that waits until the sweep captures."""

import pytest

from swarm_net.patrol_commit import CommitInput, patrol_commit
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


def _score():
    return SectorScorerConfig(2.0, 10.0, 0.5)


def _juicy():
    return SectorCandidate(2, 10.0, 10.0, 1.0)


def _sample(tx, heading, speed, vx, radius):
    return CommitInput(0.0, 0.0, tx, 0.0, 0.0, heading, speed, 1.0, 1.0, vx, 0.0, radius)


def test_outside_does_not_switch():
    out = patrol_commit(_score(), _sample(10.0, 0.2, 5.0, 5.0, 1.0), [_juicy()])
    assert out.x_m == pytest.approx(5.0, abs=1e-12)
    assert out.captured is False
    assert out.switch is False
    assert out.sector_id is None


def test_arrival_hands_off_the_best_sector():
    out = patrol_commit(_score(), _sample(4.0, 0.0, 5.0, 0.0, 1.0), [_juicy()])
    assert out.x_m == pytest.approx(4.0, abs=1e-12)
    assert out.captured is True
    assert out.switch is True
    assert out.sector_id == 2
    assert out.score == pytest.approx(119.5, abs=1e-12)


def test_an_empty_candidate_list_stays():
    out = patrol_commit(_score(), _sample(4.0, 0.0, 5.0, 0.0, 1.0), [])
    assert out.captured is True
    assert out.switch is False
    assert out.sector_id is None
