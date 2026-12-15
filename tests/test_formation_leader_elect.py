"""Unit tests for formation_leader_elect."""

import math
import pytest

from swarm_net.formation_leader_elect import (
    ElectionWeights,
    LeaderCandidate,
    elect_formation_leader,
)


def test_empty_candidates_returns_none() -> None:
    assert elect_formation_leader([]) is None


def test_filters_invalid_and_nan_candidates() -> None:
    candidates = [
        LeaderCandidate(node_id=1, health=math.nan, battery=0.9, link_quality=0.9),
        LeaderCandidate(node_id=2, health=1.5, battery=0.9, link_quality=0.9),
        LeaderCandidate(node_id=3, health=0.8, battery=0.7, link_quality=0.6),
    ]
    res = elect_formation_leader(candidates)
    assert res is not None
    assert res.leader_id == 3


def test_deterministic_tie_break_picks_lowest_node_id() -> None:
    candidates = [
        LeaderCandidate(node_id=9, health=0.8, battery=0.8, link_quality=0.8),
        LeaderCandidate(node_id=4, health=0.8, battery=0.8, link_quality=0.8),
    ]
    res = elect_formation_leader(candidates)
    assert res is not None
    assert res.leader_id == 4


def test_reject_score_gap_at_or_below_one_e_minus_twelve() -> None:
    weights = ElectionWeights()

    def candidates(dh: float):
        return [
            LeaderCandidate(node_id=2, health=1.0, battery=0.0, link_quality=0.0),
            LeaderCandidate(node_id=1, health=1.0 - dh, battery=0.0, link_quality=0.0),
        ]

    res0 = elect_formation_leader(candidates(0.0), weights)
    assert res0 is not None
    assert res0.leader_id == 1
    assert res0.score == 0.4

    with pytest.raises(ValueError, match="score gap must exceed 1e-12"):
        elect_formation_leader(candidates(2.5e-12), weights)

    res_above = elect_formation_leader(candidates(2.5001e-12), weights)
    assert res_above is not None
    assert res_above.leader_id == 2
    assert res_above.score == 0.4

    res_wide = elect_formation_leader(candidates(2.5e-11), weights)
    assert res_wide is not None
    assert res_wide.leader_id == 2
    assert res_wide.score == 0.4


def test_highest_weighted_score_wins() -> None:
    candidates = [
        LeaderCandidate(node_id=1, health=0.6, battery=0.9, link_quality=0.9),
        LeaderCandidate(node_id=2, health=0.95, battery=0.85, link_quality=0.8),
    ]
    res = elect_formation_leader(candidates, ElectionWeights())
    assert res is not None
    assert res.leader_id == 2
    assert res.score == pytest.approx(0.95 * 0.4 + 0.85 * 0.35 + 0.8 * 0.25)
