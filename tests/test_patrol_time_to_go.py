"""Unit tests for patrol_time_to_go."""

import math
import pytest

from swarm_net.patrol_time_to_go import TimeToGoInput, patrol_time_to_go


def test_divides_remaining_distance_by_speed() -> None:
    eta = patrol_time_to_go(TimeToGoInput(remaining_m=5.0, speed_mps=2.5))
    assert eta == pytest.approx(2.0, abs=1e-12)


def test_zero_remaining_is_zero_even_when_stopped() -> None:
    eta = patrol_time_to_go(TimeToGoInput(remaining_m=0.0, speed_mps=0.0))
    assert eta == 0.0


def test_rejects_stopped_vehicle_with_distance_left() -> None:
    with pytest.raises(ValueError, match="speed_mps must be > 0 when remaining_m > 0"):
        patrol_time_to_go(TimeToGoInput(remaining_m=4.0, speed_mps=0.0))


def test_rejects_non_finite_and_negative() -> None:
    with pytest.raises(ValueError, match="remaining_m must be finite and >= 0"):
        patrol_time_to_go(TimeToGoInput(remaining_m=math.nan, speed_mps=1.0))
    with pytest.raises(ValueError, match="remaining_m must be finite and >= 0"):
        patrol_time_to_go(TimeToGoInput(remaining_m=-1.0, speed_mps=1.0))
