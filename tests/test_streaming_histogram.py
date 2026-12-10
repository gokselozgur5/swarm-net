import math
import pytest

from swarm_net.streaming_histogram import StreamingHistogram


def test_rejects_invalid_config():
    with pytest.raises(ValueError):
        StreamingHistogram(math.nan, 10.0, 5)
    with pytest.raises(ValueError):
        StreamingHistogram(0.0, math.inf, 5)
    with pytest.raises(ValueError):
        StreamingHistogram(10.0, 5.0, 5)
    with pytest.raises(ValueError):
        StreamingHistogram(0.0, 10.0, 0)


def test_records_buckets_underflow_and_overflow():
    h = StreamingHistogram(0.0, 10.0, 2)
    with pytest.raises(ValueError):
        h.record(math.nan)
    h.record(-1.0)
    h.record(2.5)
    h.record(7.5)
    h.record(10.0)
    assert h.total_count == 4
    assert h.underflow == 1
    assert h.overflow == 1
    assert h.bins == [1, 1]


def test_computes_linear_interpolated_quantiles():
    h = StreamingHistogram(0.0, 100.0, 10)
    assert h.quantile(0.5) is None
    for i in range(10):
        h.record(i * 10.0 + 5.0)
    assert h.quantile(0.5) == pytest.approx(50.0)
    assert h.quantile(0.95) == pytest.approx(95.0)
    assert h.quantile(1.5) is None
