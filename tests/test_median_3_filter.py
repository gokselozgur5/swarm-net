"""Unit tests for swarm_net.median_3_filter."""

import math
import pytest

from swarm_net.median_3_filter import Median3Filter


def test_invalid_window_raises() -> None:
    with pytest.raises(ValueError):
        Median3Filter(window=4)


def test_rejects_non_finite_inputs() -> None:
    flt = Median3Filter(window=3)
    for bad in (math.nan, math.inf, -math.inf):
        with pytest.raises(ValueError):
            flt.update(bad)
    assert flt.last_valid is None


def test_three_point_spike_rejection() -> None:
    flt = Median3Filter(window=3)
    assert flt.update(10.0) == 10.0
    assert flt.update(1000.0) == 505.0
    assert flt.update(10.2) == 10.2


def test_five_point_double_spike_rejection() -> None:
    flt = Median3Filter(window=5)
    for sample in (5.0, 900.0, 5.1, -800.0):
        flt.update(sample)
    assert flt.update(5.2) == 5.1


def test_four_samples_use_the_even_median() -> None:
    flt = Median3Filter(window=5)
    flt.update(0.0)
    flt.update(0.0)
    flt.update(10.0)
    assert flt.update(10.0) == 5.0


def test_reset_clears_history() -> None:
    flt = Median3Filter(window=3)
    flt.update(12.0)
    flt.reset()
    assert flt.last_valid is None
    assert flt.update(1.0) == 1.0
