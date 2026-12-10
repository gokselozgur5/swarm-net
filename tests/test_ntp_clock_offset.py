"""Unit tests for 4-timestamp NTP/PTP clock offset and min-delay filter."""

import math
import pytest
from swarm_net.ntp_clock_offset import MinDelayFilter, NtpSample, compute_estimate


def test_symmetric_offset_and_rtt() -> None:
    est = compute_estimate(NtpSample(10.0, 10.51, 10.52, 10.03))
    assert math.isclose(est.offset_sec, 0.5, abs_tol=1e-9)
    assert math.isclose(est.rtt_sec, 0.02, abs_tol=1e-9)


@pytest.mark.parametrize(
    "sample",
    [
        NtpSample(math.nan, 1.0, 1.0, 2.0),
        NtpSample(5.0, 5.0, 5.0, 4.0),
        NtpSample(1.0, 3.0, 2.0, 4.0),
        NtpSample(1.0, 1.0, 2.0, 1.5),
    ],
)
def test_invalid_and_non_monotonic_guards(sample: NtpSample) -> None:
    with pytest.raises(ValueError):
        compute_estimate(sample)


def test_min_delay_filter_selects_lowest_rtt_and_drops_outliers() -> None:
    flt = MinDelayFilter(window_size=2, max_rtt_sec=0.1)
    assert flt.push(NtpSample(0.0, 0.2, 0.2, 0.5)) is None
    assert flt.best() is None
    b1 = flt.push(NtpSample(1.0, 1.51, 1.52, 1.05))
    assert b1 is not None and math.isclose(b1.rtt_sec, 0.04, abs_tol=1e-9)
    b2 = flt.push(NtpSample(2.0, 2.51, 2.52, 2.03))
    assert b2 is not None and math.isclose(b2.rtt_sec, 0.02, abs_tol=1e-9)
    b3 = flt.push(NtpSample(3.0, 3.51, 3.52, 3.06))
    assert b3 is not None and math.isclose(b3.rtt_sec, 0.02, abs_tol=1e-9)
