"""Unit tests for UGV-UAV cooperative rendezvous and carrier sync."""

import math

import pytest

from swarm_net.coop_ugv import (
    CarrierPose,
    CarrierSyncController,
    RendezvousPlan,
    RendezvousState,
    predict_rendezvous,
)


def test_predict_rendezvous_intercepts_moving_ugv() -> None:
    uav = CarrierPose(0.0, 0.0, 10.0, 0.0, 0.0)
    ugv = CarrierPose(30.0, 0.0, 0.0, 0.0, 4.0)
    plan = predict_rendezvous(uav, ugv, uav_speed=5.0)
    assert plan.reachable is True
    assert plan.time_s == pytest.approx(10.0, abs=1e-6)
    assert plan.x == pytest.approx(30.0, abs=1e-6)
    assert plan.y == pytest.approx(40.0, abs=1e-6)


def test_predict_rendezvous_unreachable_when_slower() -> None:
    uav = CarrierPose(0.0, 0.0, 10.0, 0.0, 0.0)
    ugv = CarrierPose(50.0, 0.0, 0.0, 10.0, 0.0)
    plan = predict_rendezvous(uav, ugv, uav_speed=5.0)
    assert plan.reachable is False


def test_carrier_sync_lifecycle_approach_align_dock() -> None:
    ctrl = CarrierSyncController(align_radius_m=2.0, dock_alt_m=0.3)
    ugv = CarrierPose(20.0, 0.0, 0.5, 2.0, 0.0)
    state, _ = ctrl.step(CarrierPose(0.0, 0.0, 5.0, 0.0, 0.0), ugv, 6.0, 80.0)
    assert state == RendezvousState.APPROACH
    state, cmd = ctrl.step(CarrierPose(19.0, 0.0, 2.0, 2.0, 0.0), ugv, 6.0, 80.0)
    assert state == RendezvousState.ALIGN
    assert cmd[2] < 0.0
    state, cmd = ctrl.step(CarrierPose(20.0, 0.0, 0.6, 2.0, 0.0), ugv, 6.0, 80.0)
    assert state == RendezvousState.DOCKED
    assert cmd == (2.0, 0.0, 0.0)


def test_carrier_sync_aborts_on_low_battery() -> None:
    ctrl = CarrierSyncController(min_battery_pct=15.0)
    ugv = CarrierPose(10.0, 0.0, 0.0, 1.0, 0.0)
    state, cmd = ctrl.step(CarrierPose(0.0, 0.0, 5.0, 0.0, 0.0), ugv, 5.0, 10.0)
    assert state == RendezvousState.ABORTED
    assert cmd == (0.0, 0.0, 0.0)


def test_coop_ugv_rejects_non_finite_and_invalid_inputs() -> None:
    uav = CarrierPose(0.0, 0.0, 5.0, 0.0, 0.0)
    ugv = CarrierPose(10.0, 0.0, 0.0, 1.0, 0.0)
    plan_nan = predict_rendezvous(uav, ugv, float("nan"))
    assert plan_nan.reachable is False
    assert plan_nan.time_s == 0.0
    plan_neg_max = predict_rendezvous(uav, ugv, 5.0, max_time_s=-1.0)
    assert plan_neg_max.reachable is False
    assert plan_neg_max.time_s == 0.0
    ctrl = CarrierSyncController(min_battery_pct=15.0)
    state, cmd = ctrl.step(uav, ugv, 5.0, float("nan"))
    assert state == RendezvousState.ABORTED
    assert cmd == (0.0, 0.0, 0.0)
    state, cmd = ctrl.step(uav, ugv, -5.0, 80.0)
    assert state == RendezvousState.ABORTED
    assert cmd == (0.0, 0.0, 0.0)


def test_tiny_rendezvous_gap_at_epsilon_raises() -> None:
    def plan(separation_m: float):
        return predict_rendezvous(
            CarrierPose(0.0, 0.0, 0.0, 0.0, 0.0),
            CarrierPose(separation_m, 0.0, 0.0, 0.0, 0.0),
            1e-5,
        )

    coincident = plan(0.0)
    assert coincident.time_s == 0.0
    assert coincident.reachable is True
    with pytest.raises(ValueError, match="separation squared must exceed 1e-9"):
        plan(math.sqrt(1e-9))
    just_above = plan(math.sqrt(1.000001e-9))
    assert just_above.time_s == 120.0
    assert just_above.reachable is False


def test_reject_rendezvous_along_track_rate_below_epsilon() -> None:
    uav = CarrierPose(0.0, 0.0, 0.0, 0.0, 0.0)

    def plan(vx: float, speed: float) -> RendezvousPlan:
        return predict_rendezvous(
            uav, CarrierPose(1e-4, 0.0, 0.0, vx, 0.0), speed, 120.0
        )

    assert plan(0.0, 1e-6) == RendezvousPlan(0.0001, 0.0, 120.0, False)
    with pytest.raises(ValueError, match="along-track rate must reach 1e-9"):
        plan(-4.999999999999999e-06, 4.999999999999999e-06)
    assert plan(-5e-06, 5e-06) == RendezvousPlan(5e-05, 0.0, 10.0, True)
    assert plan(-4.9999999999999996e-05, 4.9999999999999996e-05) == RendezvousPlan(
        5.000000000000001e-05, 0.0, 1.0, True
    )
