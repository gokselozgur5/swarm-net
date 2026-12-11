"""Unit tests for patrol_track_step."""

import math
import pytest

from swarm_net.patrol_track_step import TrackPose, TrackStepInput, step_patrol_track


def _inp(x: float, y: float, tx: float, ty: float, speed: float, dt: float) -> TrackStepInput:
    return TrackStepInput(
        pose=TrackPose(x_m=x, y_m=y),
        target=TrackPose(x_m=tx, y_m=ty),
        speed_mps=speed,
        dt_s=dt,
    )


def test_walks_halfway_and_keeps_the_start() -> None:
    out = step_patrol_track(_inp(0.0, 0.0, 10.0, 0.0, 5.0, 1.0))
    assert out.pose.x_m == pytest.approx(5.0, abs=1e-12)
    assert out.pose.y_m == pytest.approx(0.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(5.0, abs=1e-12)
    assert out.reached is False


def test_stops_on_the_target_without_overshoot() -> None:
    out = step_patrol_track(_inp(8.0, 0.0, 10.0, 0.0, 5.0, 1.0))
    assert out.pose.x_m == pytest.approx(10.0, abs=1e-12)
    assert out.remaining_m == 0.0
    assert out.reached is True


def test_an_exact_station_keeps_no_residual_distance() -> None:
    out = step_patrol_track(_inp(16.0, 0.0, 16.5, 0.0, 0.5 / 1.9, 1.9))
    assert out.pose.x_m == 16.5
    assert out.pose.y_m == 0.0
    assert out.remaining_m == 0.0
    assert out.reached is True


def test_a_shorter_step_keeps_its_pose_and_a_positive_remaining() -> None:
    out = step_patrol_track(_inp(16.0, 0.0, 16.5, 0.0, 0.5 / 1.9, 1.0))
    assert out.pose.x_m == 16.263157894736842
    assert out.pose.y_m == 0.0
    assert out.pose.x_m != 16.5
    assert out.remaining_m > 0.0
    assert out.reached is False


def test_zero_speed_holds_a_nonzero_pose() -> None:
    out = step_patrol_track(_inp(1.0, -2.0, 1.0, 4.0, 0.0, 1.0))
    assert out.pose.x_m == pytest.approx(1.0, abs=1e-12)
    assert out.pose.y_m == pytest.approx(-2.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(6.0, abs=1e-12)
    assert out.reached is False


def test_rejects_non_finite_and_bad_step() -> None:
    with pytest.raises(ValueError, match="pose.x_m must be finite"):
        step_patrol_track(_inp(math.nan, 0.0, 1.0, 0.0, 1.0, 1.0))
    with pytest.raises(ValueError, match="speed_mps must be finite and >= 0"):
        step_patrol_track(_inp(0.0, 0.0, 1.0, 0.0, -0.1, 1.0))
    with pytest.raises(ValueError, match="dt_s must be finite and > 0"):
        step_patrol_track(_inp(0.0, 0.0, 1.0, 0.0, 1.0, 0.0))
