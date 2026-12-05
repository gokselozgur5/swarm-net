"""Unit tests for multi-UAV charging dock and turnaround scheduler."""

import pytest

from swarm_net.dock_scheduler import (
    DockScheduler,
    DockSchedulerConfig,
    TurnaroundRequest,
    estimate_turnaround,
)


def test_validation_rejects_invalid_inputs() -> None:
    with pytest.raises(ValueError):
        DockSchedulerConfig(target_soc_pct=0.0)
    with pytest.raises(ValueError):
        DockSchedulerConfig(charge_rate_pct_per_min=-1.0)
    with pytest.raises(ValueError):
        TurnaroundRequest(uav_id=" ", battery_pct=50.0)
    with pytest.raises(ValueError):
        TurnaroundRequest(uav_id="uav-1", battery_pct=110.0)
    with pytest.raises(ValueError):
        DockScheduler([])
    with pytest.raises(ValueError):
        DockScheduler(["pad-1", "pad-1"])


def test_turnaround_time_estimation() -> None:
    cfg = DockSchedulerConfig(
        target_soc_pct=95.0,
        charge_rate_pct_per_min=5.0,
        landing_overhead_s=20.0,
        swap_takeoff_overhead_s=10.0,
    )
    est = estimate_turnaround(TurnaroundRequest("uav-1", battery_pct=45.0), cfg)
    assert est.charge_time_s == pytest.approx(600.0)
    assert est.total_turnaround_s == pytest.approx(630.0)
    full = estimate_turnaround(TurnaroundRequest("uav-2", battery_pct=98.0), cfg)
    assert full.charge_time_s == pytest.approx(0.0)
    assert full.total_turnaround_s == pytest.approx(30.0)


def test_priority_and_margin_queue_ordering() -> None:
    sched = DockScheduler(["pad-1"])
    sched.enqueue(TurnaroundRequest("uav-hi", battery_pct=60.0, reserve_margin_pct=15.0, priority=2))
    sched.enqueue(TurnaroundRequest("uav-tight", battery_pct=30.0, reserve_margin_pct=20.0, priority=1))
    sched.enqueue(TurnaroundRequest("uav-loose", battery_pct=45.0, reserve_margin_pct=20.0, priority=1))
    sched.enqueue(TurnaroundRequest("uav-crit", battery_pct=12.0, reserve_margin_pct=15.0, priority=0))
    assert [r.uav_id for r in sched.pending_queue()] == ["uav-crit", "uav-hi", "uav-tight", "uav-loose"]

