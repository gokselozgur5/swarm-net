import pytest

from swarm_net.telemetry_pool_alloc import PoolError, TelemetryPoolAlloc


def test_rejects_zero_capacity() -> None:
    with pytest.raises(PoolError, match="positive"):
        TelemetryPoolAlloc(0)


def test_allocate_release_and_watermark() -> None:
    pool = TelemetryPoolAlloc(3)
    h0 = pool.allocate()
    h1 = pool.allocate()
    assert pool.stats().high_watermark == 2
    assert pool.stats().utilization_bps == 6666
    pool.release(h0)
    assert not pool.is_allocated(h0)
    assert pool.is_allocated(h1)
    assert pool.stats().high_watermark == 2


def test_rejects_exhaustion_invalid_and_double_free() -> None:
    pool = TelemetryPoolAlloc(1)
    h = pool.allocate()
    with pytest.raises(PoolError, match="exhausted"):
        pool.allocate()
    with pytest.raises(PoolError, match="invalid"):
        pool.release(99)
    pool.release(h)
    with pytest.raises(PoolError, match="double free"):
        pool.release(h)
