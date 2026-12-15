import math
import pytest

from swarm_net.relay_chain_placement import Point3D, RelayConfig, plan_relay_chain


def test_direct_link_needs_no_relays():
    cfg = RelayConfig(max_hop_distance_m=100.0, min_altitude_m=10.0, max_relays=5)
    plan = plan_relay_chain(Point3D(0.0, 0.0, 20.0), Point3D(60.0, 0.0, 20.0), cfg)
    assert plan.hop_count == 1
    assert plan.relays == []
    assert math.isclose(plan.hop_distance_m, 60.0)


def test_multi_hop_places_relays_with_altitude_clearance():
    cfg = RelayConfig(max_hop_distance_m=100.0, min_altitude_m=25.0, max_relays=5)
    plan = plan_relay_chain(Point3D(0.0, 0.0, 10.0), Point3D(300.0, 0.0, 10.0), cfg)
    assert plan.hop_count == 3
    assert len(plan.relays) == 2
    assert math.isclose(plan.relays[0].x, 100.0)
    assert math.isclose(plan.relays[0].z, 25.0)


def test_plan_relay_chain_drops_extra_hop_past_integer():
    cfg = RelayConfig(max_hop_distance_m=0.1, min_altitude_m=0.0, max_relays=8)
    src = Point3D(0.0, 0.0, 0.0)

    x = 0.1 + 0.1 + 0.1
    plan = plan_relay_chain(src, Point3D(x, 0.0, 0.0), cfg)
    assert plan.hop_count == 3
    assert len(plan.relays) == 2
    assert math.isclose(plan.hop_distance_m, x / 3)

    x = 0.3
    plan = plan_relay_chain(src, Point3D(x, 0.0, 0.0), cfg)
    assert plan.hop_count == 3
    assert len(plan.relays) == 2
    assert plan.hop_distance_m == 0.09999999999999999

    x = 0.1
    plan = plan_relay_chain(src, Point3D(x, 0.0, 0.0), cfg)
    assert plan.hop_count == 1
    assert len(plan.relays) == 0
    assert plan.hop_distance_m == 0.1

    x = 0.2
    plan = plan_relay_chain(src, Point3D(x, 0.0, 0.0), cfg)
    assert plan.hop_count == 2
    assert len(plan.relays) == 1
    assert plan.hop_distance_m == 0.1


def test_rejects_invalid_and_excess_relays():
    cfg = RelayConfig(max_hop_distance_m=50.0, min_altitude_m=0.0, max_relays=1)
    with pytest.raises(ValueError, match="finite"):
        plan_relay_chain(Point3D(math.nan, 0.0, 0.0), Point3D(10.0, 0.0, 0.0), cfg)
    with pytest.raises(ValueError, match="max_relays"):
        plan_relay_chain(Point3D(0.0, 0.0, 0.0), Point3D(200.0, 0.0, 0.0), cfg)
