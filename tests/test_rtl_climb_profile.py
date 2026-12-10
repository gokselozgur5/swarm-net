import math
import pytest

from swarm_net.rtl_climb_profile import RtlConfig, RtlPhase, RtlPlanner


def _base_cfg() -> RtlConfig:
    return RtlConfig(
        rtl_alt_m=40.0,
        terrain_floor_m=50.0,
        climb_rate_mps=2.0,
        cruise_speed_mps=10.0,
        descent_rate_mps=1.0,
        arrival_radius_m=5.0,
        landing_alt_m=0.0,
    )


def test_rejects_invalid_config() -> None:
    bad_speed = RtlConfig(40.0, 50.0, 0.0, 10.0, 1.0, 5.0)
    with pytest.raises(ValueError):
        RtlPlanner(bad_speed)
    bad_nan = RtlConfig(math.nan, 50.0, 2.0, 10.0, 1.0, 5.0)
    with pytest.raises(ValueError):
        RtlPlanner(bad_nan)


def test_transitions_through_all_phases_with_terrain_floor() -> None:
    planner = RtlPlanner(_base_cfg())
    c1 = planner.step(20.0, 105.0)
    assert c1.phase == RtlPhase.CLIMB
    assert c1.target_alt_m == 50.0

    c2 = planner.step(50.0, 105.0)
    assert c2.phase == RtlPhase.CRUISE_HOME
    assert c2.target_groundspeed_mps == 10.0

    c3 = planner.step(50.0, 4.0)
    assert c3.phase == RtlPhase.DESCEND
    assert c3.target_climbrate_mps == -1.0

    c4 = planner.step(0.1, 1.0)
    assert c4.phase == RtlPhase.LANDED
    assert c4.target_climbrate_mps == 0.0


def test_computes_eta_from_climb_phase() -> None:
    planner = RtlPlanner(_base_cfg())
    eta = planner.estimate_eta_s(30.0, 105.0)
    assert math.isclose(eta, 70.0, rel_tol=1e-6)
