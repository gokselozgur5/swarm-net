"""Unit tests for the 2nd-order biquad notch filter."""

import math
import pytest

from swarm_net.biquad_notch_filter import BiquadNotchFilter


def test_rejects_invalid_params_and_inputs() -> None:
    with pytest.raises(ValueError):
        BiquadNotchFilter(0.0, 50.0, 2.0)
    with pytest.raises(ValueError):
        BiquadNotchFilter(1000.0, 500.0, 2.0)
    with pytest.raises(ValueError):
        BiquadNotchFilter(1000.0, 100.0, float("nan"))

    flt = BiquadNotchFilter(1000.0, 100.0, 4.0)
    with pytest.raises(ValueError):
        flt.step(float("inf"))


def test_attenuates_notch_frequency_and_passes_dc() -> None:
    flt = BiquadNotchFilter(1000.0, 100.0, 5.0)
    dc_out = 0.0
    for _ in range(400):
        dc_out = flt.step(1.0)
    assert math.isclose(dc_out, 1.0, abs_tol=1e-6)

    flt.reset()
    peak = 0.0
    for n in range(600):
        x = math.sin(2.0 * math.pi * 100.0 * n / 1000.0)
        y = flt.step(x)
        if n >= 400:
            peak = max(peak, abs(y))
    assert peak < 0.02


def test_retune_shifts_notch_frequency() -> None:
    flt = BiquadNotchFilter(1000.0, 100.0, 5.0)
    flt.retune(250.0, 5.0)
    peak = 0.0
    for n in range(600):
        x = math.sin(2.0 * math.pi * 250.0 * n / 1000.0)
        y = flt.step(x)
        if n >= 400:
            peak = max(peak, abs(y))
    assert peak < 0.02
