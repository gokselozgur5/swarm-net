"""Unit tests for the sliding-window Hampel outlier filter."""

import math
import pytest

from swarm_net.hampel_outlier_filter import HampelConfig, HampelFilter


def test_rejects_invalid_config_and_non_finite_samples() -> None:
    with pytest.raises(ValueError):
        HampelFilter(HampelConfig(window_size=4, n_sigma=3.0))
    with pytest.raises(ValueError):
        HampelFilter(HampelConfig(window_size=5, n_sigma=0.0))
    flt = HampelFilter(HampelConfig(window_size=5, n_sigma=3.0))
    with pytest.raises(ValueError):
        flt.update(math.nan)
    with pytest.raises(ValueError):
        flt.update(math.inf)


def test_replaces_spike_and_preserves_normal_telemetry() -> None:
    flt = HampelFilter(HampelConfig(window_size=5, n_sigma=3.0))
    for s in (10.0, 10.2, 9.9, 10.1, 10.0):
        out = flt.update(s)
        assert not out.is_outlier
        assert out.value == s
    spike = flt.update(95.0)
    assert spike.is_outlier
    assert math.isclose(spike.value, spike.median, abs_tol=1e-12)


def test_handles_flatline_zero_mad_and_reset() -> None:
    flt = HampelFilter(HampelConfig(window_size=3, n_sigma=3.0))
    for _ in range(3):
        assert not flt.update(5.0).is_outlier
    spike = flt.update(6.5)
    assert spike.is_outlier
    assert spike.value == 5.0
    flt.reset()
    assert not flt.update(6.5).is_outlier
