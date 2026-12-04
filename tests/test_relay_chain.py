"""Unit tests for multi-hop airborne RF relay chain positioning."""

import pytest

from swarm_net.relay_chain import (
    ChainConfig,
    Point3D,
    distance_3d,
    plan_relay_chain,
    required_relays,
)


def test_required_relays_boundaries() -> None:
    assert required_relays(500.0, 1000.0) == 0
    assert required_relays(1000.0, 1000.0) == 0
    assert required_relays(1001.0, 1000.0) == 1
    assert required_relays(3000.0, 1000.0) == 2
    with pytest.raises(ValueError):
        required_relays(100.0, 0.0)


def test_plan_relay_chain_direct_link() -> None:
    src = Point3D(0.0, 0.0, 100.0)
    dst = Point3D(100.0, 0.0, 100.0)
    plan = plan_relay_chain(src, dst, ChainConfig(max_hop_range_m=500.0))
    assert plan.relays == []
    assert plan.hop_distances_m == [100.0]
    assert plan.is_feasible is True


def test_plan_relay_chain_multi_hop_and_altitude_clamp() -> None:
    src = Point3D(0.0, 0.0, 10.0)
    dst = Point3D(300.0, 0.0, 10.0)
    cfg = ChainConfig(max_hop_range_m=120.0, min_altitude_m=60.0)
    plan = plan_relay_chain(src, dst, cfg)
    assert len(plan.relays) == 2
    assert all(r.z == 60.0 for r in plan.relays)
    assert plan.relays[0].x == pytest.approx(100.0)
    assert plan.relays[1].x == pytest.approx(200.0)
    assert distance_3d(src, plan.relays[0]) > 100.0
    assert plan.is_feasible is True
