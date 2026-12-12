import math
import pytest

from swarm_net.sliding_window_sum import SlidingWindowSum


def test_rejects_zero_window_and_non_finite_samples() -> None:
    with pytest.raises(ValueError, match="capacity"):
        SlidingWindowSum(0)
    tracker = SlidingWindowSum(3)
    with pytest.raises(ValueError, match="finite"):
        tracker.push(math.nan)
    with pytest.raises(ValueError, match="finite"):
        tracker.push(math.inf)


def test_tracks_sliding_sum_mean_min_and_max() -> None:
    tracker = SlidingWindowSum(3)
    assert tracker.snapshot().count == 0
    s1 = tracker.push(10.0)
    assert (s1.count, s1.sum, s1.mean, s1.min, s1.max) == (1, 10.0, 10.0, 10.0, 10.0)
    tracker.push(20.0)
    s3 = tracker.push(5.0)
    assert (s3.count, s3.sum, s3.min, s3.max) == (3, 35.0, 5.0, 20.0)
    s4 = tracker.push(15.0)
    assert (s4.count, s4.sum, s4.min, s4.max) == (3, 40.0, 5.0, 20.0)
    s5 = tracker.push(25.0)
    assert (s5.count, s5.sum, s5.min, s5.max) == (3, 45.0, 5.0, 25.0)


def test_rejects_non_finite_capacity_and_keeps_unit_window() -> None:
    with pytest.raises(ValueError):
        SlidingWindowSum(float("nan"))
    tracker = SlidingWindowSum(1)
    tracker.push(1.0)
    snap = tracker.push(2.0)
    assert snap.mean == 2.0
    assert snap.count == 1
