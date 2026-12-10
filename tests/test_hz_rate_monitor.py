"""Unit tests for swarm_net.hz_rate_monitor."""

import math
import pytest

from swarm_net.hz_rate_monitor import HzRateMonitor


def test_guards_reject_invalid_inputs() -> None:
    with pytest.raises(ValueError):
        HzRateMonitor(0, 1.0)
    with pytest.raises(ValueError):
        HzRateMonitor(4, 0.0)
    with pytest.raises(ValueError):
        HzRateMonitor(4, math.nan)
    mon = HzRateMonitor(4, 1.0)
    with pytest.raises(ValueError):
        mon.record_sample(math.inf)
    mon.record_sample(10.0)
    with pytest.raises(ValueError):
        mon.record_sample(9.5)
    with pytest.raises(ValueError):
        mon.is_stale(math.nan)


def test_sliding_hz_jitter_and_staleness() -> None:
    mon = HzRateMonitor(2, 0.5)
    assert mon.is_stale(0.0) is True
    assert mon.stats() is None
    for ts in (1.0, 1.1, 1.3, 1.4):
        mon.record_sample(ts)
    stats = mon.stats()
    assert stats is not None
    assert math.isclose(stats.hz, 1.0 / 0.15, rel_tol=1e-6)
    assert math.isclose(stats.min_dt_s, 0.1, abs_tol=1e-9)
    assert math.isclose(stats.max_dt_s, 0.2, abs_tol=1e-9)
    assert math.isclose(stats.std_dt_s, 0.05, abs_tol=1e-9)
    assert stats.sample_count == 3
    assert mon.is_stale(1.8) is False
    assert mon.is_stale(2.0) is True
