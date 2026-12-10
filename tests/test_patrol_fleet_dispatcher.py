import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig, PatrolBatteryDecision
from swarm_net.patrol_fleet_dispatcher import (
    FleetUav,
    PatrolSector,
    UavSectorLeg,
    dispatch_patrol_fleet,
)
from swarm_net.patrol_sector_scorer import SectorScorerConfig


def battery():
    return BatteryGateConfig(
        min_reserve_soc=0.20,
        emergency_soc=0.10,
        soc_per_meter=0.001,
    )


def scorer():
    return SectorScorerConfig(
        staleness_weight=2.0,
        priority_weight=10.0,
        distance_penalty=0.5,
    )


def uav(uav_id, soc, home):
    return FleetUav(
        uav_id=uav_id,
        current_soc=soc,
        distance_home_m=home,
        headwind_factor=1.0,
    )


def sector(sector_id, age_s, priority):
    return PatrolSector(sector_id=sector_id, age_s=age_s, priority=priority)


def leg(uav_id, sector_id, distance_m):
    return UavSectorLeg(uav_id=uav_id, sector_id=sector_id, distance_m=distance_m)


def near(value, expected):
    assert abs(value - expected) < 1e-12


def test_rejects_bad_config_duplicates_and_unknown_leg():
    bad = SectorScorerConfig(
        staleness_weight=-1.0,
        priority_weight=1.0,
        distance_penalty=0.0,
    )
    b, s = battery(), scorer()
    with pytest.raises(ValueError):
        dispatch_patrol_fleet(b, bad, [], [], [])
    dup_uav = [uav(1, 0.8, 100.0), uav(1, 0.8, 100.0)]
    with pytest.raises(ValueError):
        dispatch_patrol_fleet(b, s, dup_uav, [], [])
    dup_sector = [sector(10, 1.0, 1.0), sector(10, 1.0, 1.0)]
    one = [uav(1, 0.8, 100.0)]
    with pytest.raises(ValueError):
        dispatch_patrol_fleet(b, s, one, dup_sector, [])
    known = [sector(10, 1.0, 1.0)]
    unknown = [leg(1, 99, 1.0)]
    with pytest.raises(ValueError):
        dispatch_patrol_fleet(b, s, one, known, unknown)
    assert dispatch_patrol_fleet(b, s, [], [], []) == []


def test_mixed_fleet_assigns_in_uav_id_order():
    uavs = [
        uav(4, 0.90, 50.0),
        uav(1, 0.80, 100.0),
        uav(2, 0.35, 200.0),
        uav(3, 0.09, 10.0),
    ]
    sectors = [sector(10, 30.0, 5.0), sector(20, 5.0, 1.0)]
    legs = [
        leg(1, 10, 50.0),
        leg(1, 20, 10.0),
        leg(4, 10, 10.0),
        leg(4, 20, 10.0),
    ]
    out = dispatch_patrol_fleet(battery(), scorer(), uavs, sectors, legs)
    assert len(out) == 4
    assert out[0].uav_id == 1
    assert out[0].decision == PatrolBatteryDecision.CONTINUE_PATROL
    near(out[0].required_rth_soc, 0.1)
    near(out[0].margin_soc, 0.5)
    assert out[0].sector_id == 10
    assert out[0].score == 85.0
    assert out[1].uav_id == 2
    assert out[1].decision == PatrolBatteryDecision.RETURN_TO_CHARGE
    near(out[1].required_rth_soc, 0.2)
    near(out[1].margin_soc, -0.05)
    assert out[1].sector_id is None
    assert out[1].score is None
    assert out[2].uav_id == 3
    assert out[2].decision == PatrolBatteryDecision.EMERGENCY_LAND
    near(out[2].required_rth_soc, 0.01)
    near(out[2].margin_soc, -0.12)
    assert out[2].sector_id is None
    assert out[2].score is None
    assert out[3].uav_id == 4
    assert out[3].decision == PatrolBatteryDecision.CONTINUE_PATROL
    near(out[3].required_rth_soc, 0.05)
    near(out[3].margin_soc, 0.65)
    assert out[3].sector_id == 20
    assert out[3].score == 15.0


def test_score_tie_picks_smaller_sector_id():
    sectors = [sector(7, 10.0, 2.0), sector(3, 10.0, 2.0)]
    legs = [leg(1, 7, 4.0), leg(1, 3, 4.0)]
    one = [uav(1, 0.80, 100.0)]
    out = dispatch_patrol_fleet(battery(), scorer(), one, sectors, legs)
    assert len(out) == 1
    assert out[0].decision == PatrolBatteryDecision.CONTINUE_PATROL
    assert out[0].sector_id == 3
    assert out[0].score == 38.0


def test_continue_with_no_sectors_stays_unassigned():
    one = [uav(1, 0.80, 100.0)]
    out = dispatch_patrol_fleet(battery(), scorer(), one, [], [])
    assert len(out) == 1
    assert out[0].decision == PatrolBatteryDecision.CONTINUE_PATROL
    assert out[0].sector_id is None
    assert out[0].score is None
    near(out[0].margin_soc, 0.5)
