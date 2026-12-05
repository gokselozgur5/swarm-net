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
