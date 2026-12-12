"""Unit tests for autonomous charging pad queue and precision landing."""

import math

import pytest

from swarm_net.charging_dock import ChargingDockQueue, LandingPose, PadState


def test_priority_queue_orders_by_lowest_battery_then_time() -> None:
    dock = ChargingDockQueue(["pad-1"])
    dock.enqueue("drone-a", battery_pct=45.0, requested_at=1.0)
    dock.enqueue("drone-b", battery_pct=18.0, requested_at=2.0)
    dock.enqueue("drone-c", battery_pct=18.0, requested_at=1.5)

    assert dock.assign_next() == ("pad-1", "drone-c")
    assert dock.assign_next() is None


def test_precision_landing_tolerance_and_release() -> None:
    dock = ChargingDockQueue(["pad-1"], max_pos_m=0.08, max_yaw_deg=5.0)
    dock.enqueue("drone-a", battery_pct=20.0, requested_at=1.0)
    pad_id, drone_id = dock.assign_next()

    assert dock.attempt_landing(pad_id, drone_id, LandingPose(0.10, 0.0, 1.0)) is False
    assert dock.pads[pad_id].state == PadState.LANDING

    assert dock.attempt_landing(pad_id, drone_id, LandingPose(0.03, 0.04, -3.0)) is True
    assert dock.pads[pad_id].state == PadState.CHARGING

    dock.release_pad(pad_id)
    assert dock.pads[pad_id].state == PadState.IDLE
    assert dock.pads[pad_id].assigned_drone is None


def test_invalid_inputs_raise_value_error() -> None:
    with pytest.raises(ValueError):
        ChargingDockQueue([])
    dock = ChargingDockQueue(["pad-1"])
    with pytest.raises(ValueError):
        dock.enqueue("drone-a", battery_pct=105.0, requested_at=1.0)
    with pytest.raises(ValueError):
        dock.attempt_landing("pad-1", "drone-a", LandingPose(0.0, 0.0, 0.0))


@pytest.mark.parametrize("pose", [None, LandingPose(1, 0, 0), LandingPose(0, 0, 0)])
def test_refresh_cannot_reserve_a_second_pad(pose: LandingPose | None) -> None:
    dock = ChargingDockQueue(["p1", "p2"])
    dock.enqueue("a", 30, 0)
    assert dock.assign_next() == ("p1", "a")
    if pose is not None:
        dock.attempt_landing("p1", "a", pose)
    dock.enqueue("a", 25, 1)
    assert dock.assign_next() is None
    dock.enqueue("b", 10, 2)
    assert dock.assign_next() == ("p2", "b")
    dock.release_pad("p1")
    assert dock.assign_next() is None
    dock.enqueue("a", 20, 3)
    assert dock.assign_next() == ("p1", "a")


@pytest.mark.parametrize(
    "kwargs",
    [
        {"max_pos_m": math.nan},
        {"max_pos_m": math.inf},
        {"max_pos_m": -math.inf},
        {"max_pos_m": -0.01},
        {"max_yaw_deg": math.nan},
        {"max_yaw_deg": math.inf},
        {"max_yaw_deg": -math.inf},
        {"max_yaw_deg": -1.0},
    ],
)
def test_non_finite_or_negative_landing_tolerance_raises(kwargs: dict[str, float]) -> None:
    with pytest.raises(ValueError):
        ChargingDockQueue(["p"], **kwargs)


def test_zero_tolerance_lands_exact_center() -> None:
    dock = ChargingDockQueue(["p"], max_pos_m=0.0, max_yaw_deg=0.0)
    dock.enqueue("u", 20, 0)
    pad_id, drone_id = dock.assign_next()
    assert dock.attempt_landing(pad_id, drone_id, LandingPose(0, 0, 0)) is True
    assert dock.pads[pad_id].state == PadState.CHARGING


def test_default_tolerance_lands_centered_pose() -> None:
    dock = ChargingDockQueue(["p"])
    dock.enqueue("u", 20, 0)
    pad_id, drone_id = dock.assign_next()
    assert dock.attempt_landing(pad_id, drone_id, LandingPose(0, 0, 0)) is True
    assert dock.pads[pad_id].state == PadState.CHARGING


@pytest.mark.parametrize(
    "pose",
    [
        LandingPose(math.nan, 0.0, 0.0),
        LandingPose(0.0, math.nan, 0.0),
        LandingPose(0.0, 0.0, math.nan),
        LandingPose(math.inf, 0.0, 0.0),
        LandingPose(0.0, -math.inf, 0.0),
        LandingPose(0.0, 0.0, math.inf),
    ],
)
def test_non_finite_landing_pose_raises_before_pad_changes(pose: LandingPose) -> None:
    assert LandingPose(0, 0, 0).within_tolerance() is True
    assert LandingPose(1, 0, 0).within_tolerance() is False
    with pytest.raises(ValueError):
        pose.within_tolerance()

    dock = ChargingDockQueue(["p"])
    dock.enqueue("u", 20, 0)
    pad_id, drone_id = dock.assign_next()
    assert dock.pads[pad_id].state == PadState.RESERVED
    with pytest.raises(ValueError):
        dock.attempt_landing(pad_id, drone_id, pose)
    assert dock.pads[pad_id].state == PadState.RESERVED
