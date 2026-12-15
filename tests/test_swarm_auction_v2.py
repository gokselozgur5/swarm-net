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
    solve_marginal_auction,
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


def test_large_bundle_ordering_and_bid_generation() -> None:
    start = Vec3(0.0, 0.0, 0.0)
    tasks = [
        AuctionTask("t4", Vec3(40.0, 0.0, 0.0), reward=80.0),
        AuctionTask("t1", Vec3(5.0, 0.0, 0.0), reward=80.0),
        AuctionTask("t3", Vec3(25.0, 0.0, 0.0), reward=80.0),
        AuctionTask("t5", Vec3(60.0, 0.0, 0.0), reward=80.0),
        AuctionTask("t2", Vec3(12.0, 0.0, 0.0), reward=80.0, required_capability="thermal"),
    ]
    ordered = order_bundle_tasks(start, tasks)
    assert [t.task_id for t in ordered] == ["t1", "t2", "t3", "t4", "t5"]

    agent = AuctionAgent("uav1", start, battery=100.0, capabilities=frozenset({"thermal"}))
    cfg = AuctionConfig(max_bundle_size=2, energy_per_meter=0.05)
    bids = generate_agent_bids(agent, tasks, cfg, candidate_limit=3)
    assert bids and all(len(b.task_ids) <= 2 for b in bids)
    assert all(b.net_value > 0.0 for b in bids)
    assert all(set(b.task_ids).issubset({"t1", "t2", "t3"}) for b in bids)


def test_conflict_free_bundle_resolution() -> None:
    bids = [
        BundleBid("a1", ("t1", "t2"), travel_distance=10.0, battery_used=5.0, total_cost=12.0, total_reward=100.0, net_value=88.0),
        BundleBid("a2", ("t2", "t3"), travel_distance=12.0, battery_used=6.0, total_cost=15.0, total_reward=90.0, net_value=75.0),
        BundleBid("a2", ("t3",), travel_distance=5.0, battery_used=3.0, total_cost=6.0, total_reward=50.0, net_value=44.0),
        BundleBid("a1", ("t4",), travel_distance=8.0, battery_used=4.0, total_cost=10.0, total_reward=30.0, net_value=20.0),
        BundleBid("a3", ("t4",), travel_distance=30.0, battery_used=10.0, total_cost=40.0, total_reward=25.0, net_value=-15.0),
    ]
    res = resolve_bundle_bids(bids, task_ids=("t1", "t2", "t3", "t4"))
    assert res.assignments == {"a1": ("t1", "t2"), "a2": ("t3",)}
    assert res.task_owners == {"t1": "a1", "t2": "a1", "t3": "a2"}
    assert res.unassigned_tasks == ("t4",)
    assert res.total_net_value == pytest.approx(132.0)


def test_marginal_and_greedy_bundle_strategies() -> None:
    agents = [
        AuctionAgent("east", Vec3(100.0, 0.0, 0.0), battery=95.0),
        AuctionAgent("west", Vec3(-100.0, 0.0, 0.0), battery=95.0, capabilities=frozenset({"lidar"})),
    ]
    tasks = [
        AuctionTask("e1", Vec3(95.0, 0.0, 0.0), reward=80.0),
        AuctionTask("e2", Vec3(90.0, 0.0, 0.0), reward=80.0),
        AuctionTask("w1", Vec3(-95.0, 0.0, 0.0), reward=80.0),
        AuctionTask("w_lidar", Vec3(-90.0, 0.0, 0.0), reward=90.0, required_capability="lidar"),
    ]
    cfg = AuctionConfig(max_bundle_size=2, travel_cost_weight=1.0, battery_penalty_weight=15.0)
    for strat in ("marginal", "greedy_bundles"):
        res = run_combinatorial_auction(agents, tasks, cfg, strategy=strat)
        assert res.assignments["east"] == ("e1", "e2")
        assert res.assignments["west"] == ("w1", "w_lidar")
        assert res.unassigned_tasks == ()
        assert len(res.task_owners) == 4
        assert res.total_net_value > 0.0

    empty_res = run_combinatorial_auction(agents, [], cfg)
    assert empty_res.winning_bids == ()
    assert empty_res.total_net_value == 0.0
    with pytest.raises(ValueError):
        run_combinatorial_auction(agents, tasks, cfg, strategy="unknown")


def test_marginal_auction_rejects_non_finite_bundle_size() -> None:
    agent = AuctionAgent("a", Vec3(0, 0, 0), battery=100)
    tasks = [
        AuctionTask("t1", Vec3(1, 0, 0), 20),
        AuctionTask("t2", Vec3(2, 0, 0), 20),
    ]
    finite = solve_marginal_auction([agent], tasks, AuctionConfig(max_bundle_size=1))
    assert finite.assignments == {"a": ("t1",)}
    assert finite.unassigned_tasks == ("t2",)
    with pytest.raises(ValueError):
        solve_marginal_auction(
            [agent], tasks, AuctionConfig(max_bundle_size=float("nan"))
        )


def test_evaluate_bundle_rejects_non_finite_bundle_size() -> None:
    agent = AuctionAgent("a", Vec3(0, 0, 0), battery=100)
    tasks = [
        AuctionTask("t1", Vec3(1, 0, 0), 20),
        AuctionTask("t2", Vec3(2, 0, 0), 20),
    ]
    assert evaluate_bundle(agent, tasks, AuctionConfig(max_bundle_size=1)) is None
    with pytest.raises(ValueError):
        evaluate_bundle(agent, tasks, AuctionConfig(max_bundle_size=float("nan")))


def test_evaluate_bundle_rejects_battery_below_one() -> None:
    task = AuctionTask("t", Vec3(0, 0, 0), reward=10, energy_cost=0.4)
    cfg = AuctionConfig(min_reserve_battery=0.0, energy_per_meter=0.0)

    def cost(battery: float) -> float | None:
        bid = evaluate_bundle(AuctionAgent("a", Vec3(0, 0, 0), battery=battery), [task], cfg)
        return None if bid is None else bid.total_cost

    assert cost(5.0) == pytest.approx(43.47826086956522)
    assert cost(1.0) == 1000.0
    for battery in (0.5, 0.4):
        with pytest.raises(ValueError, match="battery must be at least 1"):
            cost(battery)
    assert cost(0.39) is None


def test_generate_agent_bids_rejects_non_finite_candidate_limit() -> None:
    agent = AuctionAgent("a", Vec3(0, 0, 0), battery=100)
    tasks = [
        AuctionTask("t1", Vec3(1, 0, 0), 20),
        AuctionTask("t2", Vec3(10, 0, 0), 20),
        AuctionTask("t3", Vec3(20, 0, 0), 20),
    ]
    cfg = AuctionConfig(max_bundle_size=1)
    limited = generate_agent_bids(agent, tasks, cfg, candidate_limit=1)
    assert [b.task_ids for b in limited] == [("t1",)]
    open_bids = generate_agent_bids(agent, tasks, cfg, candidate_limit=None)
    assert [b.task_ids for b in open_bids] == [("t1",), ("t2",)]
    with pytest.raises(ValueError):
        generate_agent_bids(agent, tasks, cfg, candidate_limit=float("nan"))


def test_route_distance_reports_equal_hops() -> None:
    start = Vec3(0.0, 0.0, 0.0)

    def alt_tasks(hop: float, count: int) -> tuple[AuctionTask, ...]:
        tasks: list[AuctionTask] = []
        x = hop
        on = True
        for i in range(count):
            tasks.append(
                AuctionTask(task_id=str(i), position=Vec3(x if on else 0.0, 0.0, 0.0), reward=1.0)
            )
            on = not on
        return tuple(tasks)

    assert route_distance(start, alt_tasks(0.1, 10)) == 1.0
    assert route_distance(start, alt_tasks(3.7, 10)) == 37.0
    assert route_distance(start, (AuctionTask("0", Vec3(0.1, 0.0, 0.0), reward=1.0),)) == 0.1
    two = (
        AuctionTask("0", Vec3(0.1, 0.0, 0.0), reward=1.0),
        AuctionTask("1", Vec3(0.1 + 0.2, 0.0, 0.0), reward=1.0),
    )
    assert route_distance(start, two) == 0.30000000000000004
    assert route_distance(start, ()) == 0.0
