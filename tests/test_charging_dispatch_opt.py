"""Unit tests for priority-weighted charging dock dispatch optimizer."""

import math

import pytest

from swarm_net.charging_dispatch_opt import (
    ChargingDock,
    DispatchConfig,
    DroneChargeDemand,
    optimize_charging_dispatch,
)


def test_empty_inputs_return_empty_plan() -> None:
    plan = optimize_charging_dispatch([], [])
    assert plan.assignments == []
    assert plan.unassigned_drones == []
    assert plan.total_cost == 0.0


def test_nan_and_high_soc_filtered() -> None:
    demands = [
        DroneChargeDemand(1, (math.nan, 0.0), 0.2, 1.0),
        DroneChargeDemand(2, (0.0, 0.0), 0.8, 1.0),
    ]
    docks = [ChargingDock(10, (1.0, 0.0), 1)]
    plan = optimize_charging_dispatch(demands, docks, DispatchConfig())
    assert plan.assignments == []


def test_priority_weighted_assignment_respects_slots() -> None:
    demands = [
        DroneChargeDemand(1, (0.0, 0.0), 0.3, 1.0),
        DroneChargeDemand(2, (0.0, 0.0), 0.1, 5.0),
    ]
    docks = [ChargingDock(7, (3.0, 4.0), 1)]
    plan = optimize_charging_dispatch(demands, docks)
    assert len(plan.assignments) == 1
    assert plan.assignments[0].drone_id == 2
    assert plan.unassigned_drones == [1]


def test_finite_low_battery_assignment_cost() -> None:
    demands = [DroneChargeDemand(1, (0.0, 0.0), 0.2, 1.0)]
    docks = [ChargingDock(7, (10.0, 0.0), 1)]
    plan = optimize_charging_dispatch(demands, docks, DispatchConfig(max_soc=0.35))
    assert plan.assignments[0].dock_id == 7
    assert plan.assignments[0].cost == 18.0
    assert plan.total_cost == 18.0
    assert plan.unassigned_drones == []


def test_negative_priority_is_rejected() -> None:
    docks = [ChargingDock(7, (10.0, 0.0), 1)]
    cfg = DispatchConfig(max_soc=0.35)
    low = optimize_charging_dispatch(
        [DroneChargeDemand(1, (0.0, 0.0), 0.2, 1.0)], docks, cfg
    )
    assert low.assignments[0].cost == 18.0
    zero = optimize_charging_dispatch(
        [DroneChargeDemand(1, (0.0, 0.0), 0.2, 0.0)], docks, cfg
    )
    assert zero.assignments[0].cost == 10.0
    with pytest.raises(ValueError, match="priority must be non-negative"):
        optimize_charging_dispatch(
            [DroneChargeDemand(1, (0.0, 0.0), 0.2, -1.0)], docks, cfg
        )


def test_negative_soc_is_rejected() -> None:
    docks = [ChargingDock(7, (10.0, 0.0), 1)]
    cfg = DispatchConfig(max_soc=0.35)
    low = optimize_charging_dispatch(
        [DroneChargeDemand(1, (0.0, 0.0), 0.2, 1.0)], docks, cfg
    )
    assert low.assignments[0].cost == 18.0
    zero = optimize_charging_dispatch(
        [DroneChargeDemand(1, (0.0, 0.0), 0.0, 1.0)], docks, cfg
    )
    assert zero.assignments[0].cost == 20.0
    with pytest.raises(ValueError, match="soc must be non-negative"):
        optimize_charging_dispatch(
            [DroneChargeDemand(1, (0.0, 0.0), -1.0, 1.0)], docks, cfg
        )


def test_soc_above_one_is_rejected() -> None:
    docks = [ChargingDock(7, (10.0, 0.0), 1)]
    cfg = DispatchConfig(max_soc=2.0)
    low = optimize_charging_dispatch(
        [DroneChargeDemand(1, (0.0, 0.0), 0.2, 1.0)], docks, cfg
    )
    assert low.assignments[0].cost == 18.0
    full = optimize_charging_dispatch(
        [DroneChargeDemand(1, (0.0, 0.0), 1.0, 1.0)], docks, cfg
    )
    assert full.assignments[0].cost == 10.0
    with pytest.raises(ValueError, match="soc must not exceed 1"):
        optimize_charging_dispatch(
            [DroneChargeDemand(1, (0.0, 0.0), 1.5, 1.0)], docks, cfg
        )


def test_non_finite_config_raises() -> None:
    demands = [DroneChargeDemand(1, (0.0, 0.0), 0.2, 1.0)]
    docks = [ChargingDock(7, (10.0, 0.0), 1)]
    configs = [
        DispatchConfig(max_soc=math.nan),
        DispatchConfig(travel_weight=math.nan),
        DispatchConfig(urgency_weight=math.inf),
    ]
    for cfg in configs:
        with pytest.raises(ValueError):
            optimize_charging_dispatch(demands, docks, cfg)
