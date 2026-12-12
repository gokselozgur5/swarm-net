"""Unit tests for multi-UAV charging dock and turnaround scheduler."""

import math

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


def test_config_rejects_non_finite_schedule_inputs() -> None:
    with pytest.raises(ValueError):
        DockSchedulerConfig(charge_rate_pct_per_min=math.nan)
    with pytest.raises(ValueError):
        DockSchedulerConfig(landing_overhead_s=math.nan)
    with pytest.raises(ValueError):
        DockSchedulerConfig(swap_takeoff_overhead_s=math.inf)
    est = estimate_turnaround(TurnaroundRequest("u", 20.0))
    assert est.charge_time_s == 1800.0
    assert est.target_soc_pct == 95.0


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


def test_pad_reservation_health_and_release() -> None:
    cfg = DockSchedulerConfig(target_soc_pct=90.0, charge_rate_pct_per_min=10.0, landing_overhead_s=10.0, swap_takeoff_overhead_s=10.0)
    sched = DockScheduler(["pad-a", "pad-b"], cfg)
    sched.set_pad_health("pad-a", False)
    sched.enqueue(TurnaroundRequest("uav-1", battery_pct=40.0, priority=1))
    sched.enqueue(TurnaroundRequest("uav-1", battery_pct=50.0, priority=2))
    sched.enqueue(TurnaroundRequest("uav-2", battery_pct=60.0, priority=1))
    first = sched.reserve_next(now_s=100.0)
    assert first is not None and first.pad_id == "pad-b" and first.uav_id == "uav-1"
    assert first.start_s == pytest.approx(100.0)
    assert first.ready_at_s == pytest.approx(360.0)
    assert sched.reserve_next(now_s=110.0) is None
    assert sched.cancel("uav-2") is True
    assert sched.cancel("uav-2") is False
    sched.release_pad("pad-b", completed_at_s=370.0)
    sched.enqueue(TurnaroundRequest("uav-3", battery_pct=70.0))
    second = sched.reserve_next(now_s=350.0)
    assert second is not None and second.start_s == pytest.approx(370.0)


def test_plan_turnaround_wave_across_healthy_pads() -> None:
    cfg = DockSchedulerConfig(target_soc_pct=80.0, charge_rate_pct_per_min=10.0, landing_overhead_s=0.0, swap_takeoff_overhead_s=0.0)
    sched = DockScheduler(["pad-1", "pad-2"], cfg)
    sched.enqueue(TurnaroundRequest("uav-a", battery_pct=50.0, priority=2))
    sched.enqueue(TurnaroundRequest("uav-b", battery_pct=60.0, priority=1))
    sched.enqueue(TurnaroundRequest("uav-c", battery_pct=70.0, priority=0))
    wave = sched.plan_turnaround_wave(now_s=10.0)
    assert [(r.pad_id, r.uav_id, r.start_s, r.ready_at_s) for r in wave] == [
        ("pad-1", "uav-a", 10.0, 190.0),
        ("pad-2", "uav-b", 10.0, 130.0),
        ("pad-2", "uav-c", 130.0, 190.0),
    ]
    assert len(sched.pending_queue()) == 3




def test_refresh_of_reserved_request_cannot_claim_another_pad() -> None:
    scheduler = DockScheduler(["p1", "p2"])
    request = TurnaroundRequest("first", 40)
    scheduler.enqueue(request)
    assert scheduler.reserve_next().pad_id == "p1"

    scheduler.enqueue(TurnaroundRequest("first", 5))
    scheduler.enqueue(TurnaroundRequest("second", 10))
    assert [r.uav_id for r in scheduler.plan_turnaround_wave()] == ["second"]
    reservation = scheduler.reserve_next()
    assert (reservation.uav_id, reservation.pad_id) == ("second", "p2")
    assert scheduler.pending_queue() == []

    scheduler.release_pad("p1")
    scheduler.enqueue(request)
    assert scheduler.pending_queue() == [request]


def test_reserve_next_rejects_non_finite_now_s() -> None:
    sched = DockScheduler(["p1"])
    sched.enqueue(TurnaroundRequest("u", 20.0))
    with pytest.raises(ValueError, match="now_s must be"):
        sched.reserve_next(math.nan)
    with pytest.raises(ValueError, match="now_s must be"):
        sched.plan_turnaround_wave(math.inf)
    with pytest.raises(ValueError, match="now_s must be"):
        sched.reserve_next(-1.0)
    reserved = sched.reserve_next(10.0)
    assert reserved is not None
    assert reserved.start_s == 10.0
    assert reserved.ready_at_s == 1845.0
    assert reserved.charge_time_s == 1800.0


def test_release_pad_rejects_non_finite_completed_at_s() -> None:
    sched = DockScheduler(["p1"])
    sched.enqueue(TurnaroundRequest("u", 20.0))
    sched.reserve_next(0.0)
    pad = sched.pads["p1"]
    held = pad.available_at_s
    with pytest.raises(ValueError, match="completed_at_s must be finite"):
        sched.release_pad("p1", math.nan)
    assert (pad.reserved_uav_id, pad.available_at_s) == ("u", held)
    sched.release_pad("p1")
    assert (pad.reserved_uav_id, pad.available_at_s) == (None, held)
    sched.enqueue(TurnaroundRequest("u", 20.0))
    sched.reserve_next(0.0)
    sched.release_pad("p1", 50.0)
    assert (pad.reserved_uav_id, pad.available_at_s) == (None, 50.0)
