"""Unit tests for 3D helical loiter-climb and loiter-descent planner."""

import math
import pytest

from swarm_net.helix_climb_planner import (
    HelixClimbConfig,
    plan_helix_climb,
    sample_helix_waypoints,
)


def _default_cfg() -> HelixClimbConfig:
    return HelixClimbConfig(radius_m=50.0, airspeed_mps=20.0, max_climb_angle_rad=0.25)


def test_rejects_invalid_config_and_altitudes() -> None:
    with pytest.raises(ValueError):
        plan_helix_climb(HelixClimbConfig(0.0, 20.0, 0.25), 0.0, 100.0)
    with pytest.raises(ValueError):
        plan_helix_climb(HelixClimbConfig(math.nan, 20.0, 0.25), 0.0, 100.0)
    with pytest.raises(ValueError):
        plan_helix_climb(HelixClimbConfig(50.0, -5.0, 0.25), 0.0, 100.0)
    with pytest.raises(ValueError):
        plan_helix_climb(HelixClimbConfig(50.0, 20.0, math.pi / 2.0), 0.0, 100.0)
    with pytest.raises(ValueError):
        plan_helix_climb(_default_cfg(), math.inf, 10.0)


def test_plans_climb_descent_and_zero_delta() -> None:
    cfg = _default_cfg()
    climb = plan_helix_climb(cfg, 100.0, 250.0)
    assert climb.full_turns >= 1
    assert 0.0 < climb.climb_angle_rad <= cfg.max_climb_angle_rad + 1e-12
    assert climb.arc_length_m > 150.0

    descent = plan_helix_climb(cfg, 250.0, 100.0)
    assert descent.full_turns == climb.full_turns
    assert math.isclose(descent.vertical_pitch_m, -climb.vertical_pitch_m, rel_tol=1e-9)
    assert math.isclose(descent.arc_length_m, climb.arc_length_m, rel_tol=1e-9)

    flat = plan_helix_climb(cfg, 100.0, 100.0)
    assert flat.full_turns == 0
    assert flat.arc_length_m == 0.0


def test_samples_waypoints_along_helix() -> None:
    plan = plan_helix_climb(_default_cfg(), 0.0, 120.0)
    with pytest.raises(ValueError):
        sample_helix_waypoints(plan, 0.0, 0.0, 0.0, 1)
    wps = sample_helix_waypoints(plan, 10.0, 20.0, 0.0, 5)
    assert len(wps) == 5
    assert math.isclose(wps[0].z_m, 0.0, abs_tol=1e-9)
    assert math.isclose(wps[-1].z_m, 120.0, abs_tol=1e-9)


def test_sub_picometer_climb_still_plans_one_turn() -> None:
    cfg = HelixClimbConfig(radius_m=50.0, airspeed_mps=15.0, max_climb_angle_rad=0.2)
    plan = plan_helix_climb(cfg, 0.0, 1e-15)
    assert plan.full_turns == 1
    assert plan.arc_length_m == pytest.approx(math.tau * 50.0, rel=1e-9)


def test_plan_helix_climb_drops_extra_turn_past_integer() -> None:
    cfg = HelixClimbConfig(
        radius_m=0.15862407260009803, airspeed_mps=10.0, max_climb_angle_rad=0.1
    )
    target_three = 0.1 + 0.1 + 0.1
    plan_three = plan_helix_climb(cfg, 0.0, target_three)
    assert plan_three.full_turns == 3
    assert plan_three.vertical_pitch_m == target_three / 3

    plan_exact = plan_helix_climb(cfg, 0.0, 0.3)
    assert plan_exact.full_turns == 3
    assert plan_exact.vertical_pitch_m == 0.09999999999999999

    plan_one = plan_helix_climb(cfg, 0.0, 0.1)
    assert plan_one.full_turns == 1
    assert plan_one.vertical_pitch_m == 0.1
