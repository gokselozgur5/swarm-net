"""Unit tests for jitter_backoff_timer."""

import math
import pytest

from swarm_net.jitter_backoff_timer import BackoffConfig, JitterBackoffTimer


def test_rejects_invalid_config() -> None:
    for cfg in [
        BackoffConfig(base_ms=math.nan, max_ms=100.0),
        BackoffConfig(base_ms=10.0, max_ms=math.inf),
        BackoffConfig(base_ms=10.0, max_ms=100.0, factor=0.5),
        BackoffConfig(base_ms=50.0, max_ms=10.0),
    ]:
        with pytest.raises(ValueError):
            JitterBackoffTimer(cfg)


def test_full_jitter_deterministic_and_bounded() -> None:
    cfg = BackoffConfig(base_ms=10.0, max_ms=80.0, factor=2.0, seed=42)
    t1 = JitterBackoffTimer(cfg)
    t2 = JitterBackoffTimer(cfg)
    for i in range(8):
        d1 = t1.next_full_jitter()
        d2 = t2.next_full_jitter()
        assert d1 == d2
        assert 0.0 <= d1 <= 80.0
        assert t1.attempt == i + 1


def test_decorrelated_jitter_and_reset() -> None:
    cfg = BackoffConfig(base_ms=10.0, max_ms=100.0, factor=3.0, seed=0)
    timer = JitterBackoffTimer(cfg)
    for _ in range(5):
        d = timer.next_decorrelated_jitter()
        assert 10.0 <= d <= 100.0
    assert timer.attempt == 5
    timer.reset()
    assert timer.attempt == 0
