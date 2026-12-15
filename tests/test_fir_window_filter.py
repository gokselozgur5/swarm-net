"""Unit tests for Hamming-windowed sinc FIR low-pass filter."""

import math
import pytest

from swarm_net.fir_window_filter import FirFilterConfig, FirWindowFilter


@pytest.mark.parametrize(
    "sample_rate,cutoff,taps",
    [
        (math.nan, 10.0, 15),
        (0.0, 10.0, 15),
        (100.0, 50.0, 15),
        (100.0, 0.0, 15),
        (100.0, 10.0, 16),
        (100.0, 10.0, 1),
    ],
)
def test_rejects_invalid_configs(sample_rate: float, cutoff: float, taps: int) -> None:
    cfg = FirFilterConfig(sample_rate_hz=sample_rate, cutoff_hz=cutoff, num_taps=taps)
    with pytest.raises(ValueError):
        FirWindowFilter(cfg)


def test_taps_symmetric_and_unity_dc_gain() -> None:
    flt = FirWindowFilter(FirFilterConfig(sample_rate_hz=200.0, cutoff_hz=20.0, num_taps=21))
    assert len(flt.taps) == 21
    assert math.isclose(sum(flt.taps), 1.0, abs_tol=1e-12)
    for i in range(10):
        assert math.isclose(flt.taps[i], flt.taps[20 - i], abs_tol=1e-12)


def test_dc_passes_and_nyquist_attenuates() -> None:
    flt = FirWindowFilter(FirFilterConfig(sample_rate_hz=100.0, cutoff_hz=10.0, num_taps=31))
    out = 0.0
    for _ in range(40):
        out = flt.step(2.5)
    assert math.isclose(out, 2.5, abs_tol=1e-9)

    flt.reset()
    peak = 0.0
    for i in range(60):
        y = flt.step(1.0 if i % 2 == 0 else -1.0)
        if i >= 35:
            peak = max(peak, abs(y))
    assert peak < 0.01
    with pytest.raises(ValueError):
        flt.step(math.inf)


def test_full_equal_buffer_reports_that_sample() -> None:
    cfg = FirFilterConfig(sample_rate_hz=100.0, cutoff_hz=10.0, num_taps=11)

    flt = FirWindowFilter(cfg)
    for _ in range(11):
        last = flt.step(0.1)
    assert last == 0.1

    flt = FirWindowFilter(cfg)
    for _ in range(11):
        last = flt.step(3.7)
    assert last == 3.7

    flt = FirWindowFilter(cfg)
    for _ in range(11):
        last = flt.step(1.0)
    assert last == 1.0

    flt = FirWindowFilter(cfg)
    assert flt.step(0.1) != 0.1


def test_normalized_taps_sum_to_one() -> None:
    flt = FirWindowFilter(FirFilterConfig(sample_rate_hz=200.0, cutoff_hz=20.0, num_taps=21))
    assert sum(flt.taps) == 1.0

    flt_31 = FirWindowFilter(FirFilterConfig(sample_rate_hz=100.0, cutoff_hz=10.0, num_taps=31))
    assert sum(flt_31.taps) == 1.0
