from dataclasses import replace
import math

import pytest

from swarm_net.safe_landing_scorer import (
    LandingScorerConfig,
    LandingZoneCandidate,
    score_candidate,
    select_best_zone,
)


def test_score_feasible_and_infeasible():
    cfg = LandingScorerConfig()
    good = score_candidate(LandingZoneCandidate(1, 0.0, 0.0, 4.0, 0.0), cfg)
    assert good.feasible is True
    assert math.isclose(good.score, 1.0, rel_tol=1e-9)

    steep = score_candidate(LandingZoneCandidate(2, 20.0, 0.0, 4.0, 0.0), cfg)
    assert steep.feasible is False
    assert steep.score == 0.0


def test_select_best_zone():
    cfg = LandingScorerConfig()
    zones = [
        LandingZoneCandidate(1, 10.0, 0.2, 2.5, 200.0),
        LandingZoneCandidate(2, 2.0, 0.05, 4.0, 50.0),
        LandingZoneCandidate(3, 25.0, 0.0, 5.0, 10.0),
    ]
    best = select_best_zone(zones, cfg)
    assert best is not None
    assert best.id == 2


def test_invalid_inputs_and_empty():
    cfg = LandingScorerConfig()
    with pytest.raises(ValueError):
        score_candidate(LandingZoneCandidate(1, float("nan"), 0.1, 3.0, 10.0), cfg)
    with pytest.raises(ValueError):
        score_candidate(LandingZoneCandidate(1, 1.0, float("inf"), 3.0, 10.0), cfg)
    with pytest.raises(ValueError):
        score_candidate(LandingZoneCandidate(1, -1.0, 0.1, 3.0, 10.0), cfg)
    with pytest.raises(ValueError):
        select_best_zone([], cfg)


def test_clearance_floor_stays_one_meter():
    good = score_candidate(LandingZoneCandidate(1, 0.0, 0.0, 4.0, 0.0))
    assert good.score == 1.0
    assert good.feasible is True

    half = replace(LandingScorerConfig(), min_clearance_m=0.5)
    scored = score_candidate(LandingZoneCandidate(1, 0.0, 0.0, 0.5, 0.0), half)
    assert scored.score == pytest.approx(0.875)
    assert scored.feasible is True

    for min_clearance_m, clearance_m in ((0.4, 0.4), (0.1, 0.1), (0.0, 0.0)):
        cfg = replace(LandingScorerConfig(), min_clearance_m=min_clearance_m)
        with pytest.raises(ValueError, match="min_clearance_m must be at least 0.5"):
            score_candidate(LandingZoneCandidate(1, 0.0, 0.0, clearance_m, 0.0), cfg)
