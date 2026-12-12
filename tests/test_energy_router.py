"""Unit tests for energy-aware task and relay re-routing."""

import math
import pytest

from swarm_net.energy_router import (
    EnergyNode,
    EnergyRouterConfig,
    estimate_leg_energy_wh,
    evaluate_energy_route,
    remaining_wh_margin,
    select_handoff_candidate,
    should_trigger_rth,
    wind_adjusted_ground_speed,
)
from swarm_net.models import Vec3


def test_non_finite_cruise_speed_raises() -> None:
    direction = Vec3(10.0, 0.0, 0.0)
    wind = Vec3(0.0, 0.0, 0.0)
    with pytest.raises(ValueError):
        wind_adjusted_ground_speed(direction, wind, float("nan"))


def test_non_finite_wind_raises() -> None:
    direction = Vec3(10.0, 0.0, 0.0)
    with pytest.raises(ValueError):
        wind_adjusted_ground_speed(direction, Vec3(float("nan"), 0.0, 0.0), 10.0)
    assert wind_adjusted_ground_speed(direction, Vec3(0.0, 0.0, 0.0), 10.0) == 10.0


def test_non_finite_direction_raises() -> None:
    wind = Vec3(0.0, 0.0, 0.0)
    with pytest.raises(ValueError):
        wind_adjusted_ground_speed(Vec3(float("nan"), 0.0, 0.0), wind, 10.0)
    assert wind_adjusted_ground_speed(Vec3(0.0, 0.0, 0.0), wind, 10.0) == 10.0


def test_tiny_direction_at_epsilon_raises() -> None:
    wind = Vec3(5.0, 0.0, 0.0)
    assert wind_adjusted_ground_speed(Vec3(0.0, 0.0, 0.0), wind, 15.0) == 15.0
    with pytest.raises(ValueError, match="direction length must exceed 1e-9"):
        wind_adjusted_ground_speed(Vec3(1e-9, 0.0, 0.0), wind, 15.0)
    assert wind_adjusted_ground_speed(Vec3(1.000001e-9, 0.0, 0.0), wind, 15.0) == 20.0
    assert wind_adjusted_ground_speed(Vec3(1e-8, 0.0, 0.0), wind, 15.0) == 20.0


def test_non_finite_cruise_power_raises() -> None:
    start, end, calm = Vec3(0.0, 0.0, 0.0), Vec3(1200.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0)
    with pytest.raises(ValueError):
        estimate_leg_energy_wh(start, end, calm, EnergyRouterConfig(cruise_power_w=float("nan")))
    assert estimate_leg_energy_wh(start, end, calm) == 5.0
    with pytest.raises(ValueError):
        estimate_leg_energy_wh(start, end, cfg=EnergyRouterConfig(cruise_power_w=0.0))
    assert estimate_leg_energy_wh(start, start) == 0.0


def test_tiny_leg_at_epsilon_raises() -> None:
    wind = Vec3(5.0, 0.0, 0.0)
    origin = Vec3(0.0, 0.0, 0.0)
    assert estimate_leg_energy_wh(origin, Vec3(0.0, 0.0, 0.0), wind) == 0.0
    with pytest.raises(ValueError, match="leg length must exceed 1e-9"):
        estimate_leg_energy_wh(origin, Vec3(1e-9, 0.0, 0.0), wind)
    assert (
        estimate_leg_energy_wh(origin, Vec3(1.000001e-9, 0.0, 0.0), wind)
        == 2.9411794117647054e-12
    )
    assert estimate_leg_energy_wh(origin, Vec3(1e-8, 0.0, 0.0), wind) == 2.941176470588236e-11


def test_wind_adjusted_energy_cost_and_unreachable() -> None:
    cfg = EnergyRouterConfig(cruise_speed_mps=10.0, cruise_power_w=180.0)
    a, b = Vec3(0.0, 0.0, 50.0), Vec3(1000.0, 0.0, 50.0)
    calm = estimate_leg_energy_wh(a, b, Vec3(0.0, 0.0, 0.0), cfg)
    head = estimate_leg_energy_wh(a, b, Vec3(-5.0, 0.0, 0.0), cfg)
    tail = estimate_leg_energy_wh(a, b, Vec3(5.0, 0.0, 0.0), cfg)
    assert tail < calm < head
    assert math.isinf(estimate_leg_energy_wh(a, b, Vec3(-12.0, 0.0, 0.0), cfg))
    with pytest.raises(ValueError):
        estimate_leg_energy_wh(a, b, cfg=EnergyRouterConfig(cruise_speed_mps=0.0))


def test_remaining_wh_margin_and_rth_threshold() -> None:
    cfg = EnergyRouterConfig(cruise_speed_mps=12.0, cruise_power_w=180.0, rth_reserve_wh=15.0)
    node = EnergyNode("uav-1", Vec3(1200.0, 0.0, 50.0), remaining_wh=22.0)
    assert should_trigger_rth(node, Vec3(0.0, 0.0, 0.0), cfg) is False
    low = EnergyNode("uav-1", Vec3(1200.0, 0.0, 50.0), remaining_wh=18.0)
    assert should_trigger_rth(low, Vec3(0.0, 0.0, 0.0), cfg) is True
    assert remaining_wh_margin(low, Vec3(3600.0, 0.0, 50.0), cfg=cfg) < 0.0


def test_select_handoff_candidate_and_rth_decision() -> None:
    cfg = EnergyRouterConfig(rth_reserve_wh=15.0, min_handoff_margin_wh=10.0)
    target = Vec3(2400.0, 0.0, 50.0)
    cur = EnergyNode("uav-1", Vec3(1200.0, 0.0, 50.0), remaining_wh=20.0)
    cands = [
        EnergyNode("uav-dead", Vec3(1500.0, 0.0, 50.0), remaining_wh=90.0, alive=False),
        EnergyNode("uav-low", Vec3(1500.0, 0.0, 50.0), remaining_wh=25.0),
        EnergyNode("uav-best", Vec3(1800.0, 0.0, 50.0), remaining_wh=85.0),
    ]
    assert select_handoff_candidate(cur, target, cands, cfg=cfg) == "uav-best"
    decision = evaluate_energy_route(cur, target, cands, cfg=cfg)
    assert decision.needs_rth is True
    assert decision.handoff_node_id == "uav-best"
    assert decision.reason == "rth_threshold_reached"


def test_insufficient_margin_triggers_handoff_and_nominal() -> None:
    cfg = EnergyRouterConfig(rth_reserve_wh=15.0, min_handoff_margin_wh=10.0)
    target = Vec3(4800.0, 0.0, 50.0)
    cur = EnergyNode("uav-1", Vec3(1200.0, 0.0, 50.0), remaining_wh=30.0)
    relay = EnergyNode("uav-2", Vec3(4200.0, 0.0, 50.0), remaining_wh=80.0)
    short = evaluate_energy_route(cur, target, [relay], cfg=cfg)
    assert short.needs_rth is True
    assert short.handoff_node_id == "uav-2"
    assert short.reason == "insufficient_mission_margin"
    nominal = evaluate_energy_route(relay, target, [cur], cfg=cfg)
    assert nominal.needs_rth is False
    assert nominal.reason == "nominal"


def test_non_finite_remaining_wh_rejects_before_rth_compare() -> None:
    node = EnergyNode("a", Vec3(0.0, 0.0, 0.0), remaining_wh=math.nan, home=Vec3(100.0, 0.0, 0.0), alive=True)
    target = Vec3(10.0, 0.0, 0.0)
    with pytest.raises(ValueError):
        should_trigger_rth(node)
    with pytest.raises(ValueError):
        evaluate_energy_route(node, target, [])
    low = EnergyNode("a", Vec3(0.0, 0.0, 0.0), remaining_wh=1.0, home=Vec3(100.0, 0.0, 0.0))
    full = EnergyNode("a", Vec3(0.0, 0.0, 0.0), remaining_wh=10000.0, home=Vec3(100.0, 0.0, 0.0))
    assert should_trigger_rth(low) is True
    assert should_trigger_rth(full) is False
    dead = EnergyNode("a", Vec3(0.0, 0.0, 0.0), remaining_wh=10000.0, home=Vec3(100.0, 0.0, 0.0), alive=False)
    assert should_trigger_rth(dead) is True


def test_non_finite_rth_reserve_raises() -> None:
    node = EnergyNode("a", Vec3(0.0, 0.0, 0.0), remaining_wh=10.0, home=Vec3(0.0, 0.0, 0.0))
    with pytest.raises(ValueError):
        should_trigger_rth(node, cfg=EnergyRouterConfig(rth_reserve_wh=float("nan")))
    assert should_trigger_rth(node) is True
    high = EnergyNode("a", Vec3(0.0, 0.0, 0.0), remaining_wh=10000.0, home=Vec3(0.0, 0.0, 0.0))
    assert should_trigger_rth(high) is False
    dead = EnergyNode("a", Vec3(0.0, 0.0, 0.0), remaining_wh=10000.0, alive=False)
    assert should_trigger_rth(dead) is True


def test_non_finite_handoff_margin_raises() -> None:
    current = EnergyNode("cur", Vec3(0.0, 0.0, 0.0), 500.0, home=Vec3(0.0, 0.0, 0.0))
    candidate = EnergyNode("b", Vec3(100.0, 0.0, 0.0), 500.0, home=Vec3(100.0, 0.0, 0.0))
    target = Vec3(110.0, 0.0, 0.0)
    with pytest.raises(ValueError):
        select_handoff_candidate(
            current,
            target,
            [candidate],
            cfg=EnergyRouterConfig(min_handoff_margin_wh=float("nan")),
        )
    assert select_handoff_candidate(current, target, [candidate]) == "b"
    dead = EnergyNode("dead", Vec3(100.0, 0.0, 0.0), 500.0, home=Vec3(100.0, 0.0, 0.0), alive=False)
    assert select_handoff_candidate(current, target, [dead]) is None
