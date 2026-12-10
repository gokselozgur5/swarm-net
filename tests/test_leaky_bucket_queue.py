import math
import pytest

from swarm_net.leaky_bucket_queue import LeakyBucketQueue


def test_invalid_config_and_inputs() -> None:
    with pytest.raises(ValueError):
        LeakyBucketQueue(0.0, 1.0)
    with pytest.raises(ValueError):
        LeakyBucketQueue(10.0, math.nan)
    q = LeakyBucketQueue(10.0, 2.0)
    with pytest.raises(ValueError):
        q.step_leak(-0.5)
    with pytest.raises(ValueError):
        q.enqueue(0.0, 0.0)


def test_enqueue_drain_overflow_and_pressure() -> None:
    q = LeakyBucketQueue(10.0, 2.0)
    assert q.enqueue(6.0, 0.0) is True
    assert q.pressure_ratio() == pytest.approx(0.6)
    assert q.enqueue(5.0, 0.0) is False
    assert q.dropped_count == 1
    assert q.accepted_count == 1
    assert q.enqueue(5.0, 1.0) is True
    assert q.level == pytest.approx(9.0)
    assert q.step_leak(10.0) == pytest.approx(0.0)
