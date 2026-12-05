"""Unit tests for multi-item combinatorial task bundle auction."""

import math
import pytest

from swarm_net.models import Vec3
from swarm_net.swarm_auction_v2 import (
    AuctionAgent,
    AuctionConfig,
    AuctionTask,
    BundleBid,
    evaluate_bundle,
    generate_agent_bids,
    order_bundle_tasks,
    resolve_bundle_bids,
    route_distance,
    run_combinatorial_auction,
)


def test_config_and_model_validation() -> None:
    with pytest.raises(ValueError):
        AuctionConfig(travel_cost_weight=-0.1)
    with pytest.raises(ValueError):
        AuctionConfig(min_reserve_battery=100.0)
    with pytest.raises(ValueError):
        AuctionConfig(max_bundle_size=0)
    with pytest.raises(ValueError):
        AuctionTask(task_id=" ", position=Vec3(0, 0, 0), reward=10.0)
    with pytest.raises(ValueError):
        AuctionTask(task_id="t1", position=Vec3(0, 0, 0), reward=0.0)
    with pytest.raises(ValueError):
        AuctionTask(task_id="t1", position=Vec3(0, 0, 0), reward=math.inf)
    with pytest.raises(ValueError):
        AuctionAgent(agent_id="a1", position=Vec3(0, 0, 0), battery=105.0)
    with pytest.raises(ValueError):
        AuctionAgent(agent_id="", position=Vec3(0, 0, 0), battery=80.0)


def test_bundle_ordering_and_battery_penalty() -> None:
    start = Vec3(0.0, 0.0, 0.0)
    t_far = AuctionTask("far", Vec3(10.0, 0.0, 0.0), reward=60.0)
    t_near = AuctionTask("near", Vec3(2.0, 0.0, 0.0), reward=60.0)
    ordered = order_bundle_tasks(start, [t_far, t_near])
    assert [t.task_id for t in ordered] == ["near", "far"]
    assert route_distance(start, ordered) == pytest.approx(10.0)

    cfg = AuctionConfig(travel_cost_weight=1.0, battery_penalty_weight=20.0, min_reserve_battery=15.0)
    healthy = AuctionAgent("uav1", start, battery=95.0)
    low_bat = AuctionAgent("uav2", start, battery=25.0)
    bid_high = evaluate_bundle(healthy, [t_far, t_near], cfg)
    bid_low = evaluate_bundle(low_bat, [t_far, t_near], cfg)
    assert bid_high is not None and bid_low is not None
    assert bid_low.total_cost > bid_high.total_cost
    assert bid_high.net_value > bid_low.net_value

    too_low = AuctionAgent("uav3", start, battery=17.0)
    assert evaluate_bundle(too_low, [t_far], cfg) is None
    dead = AuctionAgent("uav4", start, battery=90.0, alive=False)
    assert evaluate_bundle(dead, [t_near], cfg) is None
    assert evaluate_bundle(healthy, [t_near, t_near], cfg) is None
