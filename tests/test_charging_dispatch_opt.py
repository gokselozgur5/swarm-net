"""Unit tests for priority-weighted charging dock dispatch optimizer."""

import math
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
