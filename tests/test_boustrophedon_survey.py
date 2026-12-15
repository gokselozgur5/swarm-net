"""Unit tests for boustrophedon_survey."""

import math
import pytest

from swarm_net.boustrophedon_survey import generate_survey


def test_rejects_invalid_inputs() -> None:
    with pytest.raises(ValueError, match="finite"):
        generate_survey(math.nan, 0.0, 100.0, 50.0, 25.0)
    with pytest.raises(ValueError, match="positive"):
        generate_survey(0.0, 0.0, 0.0, 50.0, 25.0)
    with pytest.raises(ValueError, match="non-negative"):
        generate_survey(0.0, 0.0, 100.0, 50.0, 25.0, overshoot_m=-1.0)


def test_unrotated_alternating_lanes() -> None:
    plan = generate_survey(0.0, 0.0, 100.0, 50.0, 25.0, heading_rad=0.0, overshoot_m=5.0)
    assert plan.lane_count == 3
    assert len(plan.waypoints) == 6
    assert plan.waypoints[0].x == pytest.approx(-55.0)
    assert plan.waypoints[1].x == pytest.approx(55.0)
    assert plan.waypoints[2].x == pytest.approx(55.0)
    assert plan.total_distance_m == pytest.approx(380.0)


def test_rotated_90_degrees() -> None:
    plan = generate_survey(0.0, 0.0, 100.0, 50.0, 25.0, heading_rad=math.pi / 2.0, overshoot_m=0.0)
    assert plan.waypoints[0].x == pytest.approx(25.0)
    assert plan.waypoints[0].y == pytest.approx(-50.0)


def test_generate_survey_drops_extra_lane_past_integer() -> None:
    height_sum = 0.1 + 0.1 + 0.1
    plan_sum = generate_survey(0.0, 0.0, 1.0, height_sum, 0.1)
    assert plan_sum.lane_count == 3
    assert len(plan_sum.waypoints) == 6

    plan_exact = generate_survey(0.0, 0.0, 1.0, 0.3, 0.1)
    assert plan_exact.lane_count == 3
    assert len(plan_exact.waypoints) == 6

    plan_small = generate_survey(0.0, 0.0, 1.0, 0.1, 0.1)
    assert plan_small.lane_count == 2
    assert len(plan_small.waypoints) == 4

    plan_mid = generate_survey(0.0, 0.0, 1.0, 0.2, 0.1)
    assert plan_mid.lane_count == 3
    assert len(plan_mid.waypoints) == 6
