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
)
from swarm_net.models import Vec3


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
