"""Unit tests for streaming Welford online statistics and Chan merge."""

import math
import pytest

from swarm_net.welford_online_stats import WelfordStats


def test_guards_empty_and_single_sample() -> None:
    stats = WelfordStats()
    assert stats.count == 0
    with pytest.raises(ValueError, match="insufficient samples"):
        stats.population_variance()
    with pytest.raises(ValueError, match="insufficient samples"):
        stats.sample_variance()

    stats.update(4.0)
    assert stats.count == 1
    assert stats.population_variance() == 0.0
    with pytest.raises(ValueError, match="insufficient samples"):
        stats.sample_variance()


def test_rejects_non_finite_inputs() -> None:
    stats = WelfordStats()
    for bad in (math.nan, math.inf, -math.inf):
        with pytest.raises(ValueError, match="sample must be finite"):
            stats.update(bad)
    assert stats.count == 0


def test_exact_statistics_and_chan_merge() -> None:
    samples = [2.0, 4.0, 4.0, 4.0, 5.0, 5.0, 7.0, 9.0]
    full = WelfordStats()
    left = WelfordStats()
    right = WelfordStats()
    for i, x in enumerate(samples):
        full.update(x)
        if i < 3:
            left.update(x)
        else:
            right.update(x)

    assert math.isclose(full.mean, 5.0, abs_tol=1e-12)
    assert math.isclose(full.population_variance(), 4.0, abs_tol=1e-12)
    assert math.isclose(full.population_std_dev(), 2.0, abs_tol=1e-12)
    assert math.isclose(full.sample_variance(), 32.0 / 7.0, abs_tol=1e-12)
    assert full.min_val == 2.0
    assert full.max_val == 9.0

    merged = left.merge(right)
    assert merged.count == full.count
    assert math.isclose(merged.mean, full.mean, abs_tol=1e-12)
    assert math.isclose(merged.population_variance(), full.population_variance(), abs_tol=1e-12)
    assert merged.min_val == full.min_val
    assert merged.max_val == full.max_val
