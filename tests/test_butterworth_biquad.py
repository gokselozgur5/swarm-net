"""Unit tests for swarm_net.butterworth_biquad."""

import math
import pytest

from swarm_net.butterworth_biquad import ButterworthBiquad


@pytest.mark.parametrize(
    ("fs", "fc"),
    [(0.0, 10.0), (math.nan, 10.0), (100.0, -1.0), (100.0, math.inf), (100.0, 50.0)],
)
def test_rejects_invalid_params(fs: float, fc: float) -> None:
    with pytest.raises(ValueError):
        ButterworthBiquad(fs, fc)


def test_dc_unity_gain_and_reset() -> None:
    filt = ButterworthBiquad(1000.0, 50.0)
    first = filt.step(1.0)
    for _ in range(500):
        filt.step(1.0)
    assert abs(filt.step(1.0) - 1.0) < 1e-6
    filt.reset()
    assert abs(filt.step(1.0) - first) < 1e-12


def test_cutoff_minus_3db_and_stopband_attenuation() -> None:
    fs, fc = 1000.0, 100.0

    def measure_amp(freq: float) -> float:
        filt = ButterworthBiquad(fs, fc)
        peak = 0.0
        for n in range(400):
            y = filt.step(math.sin(2.0 * math.pi * freq * n / fs))
            if n >= 200:
                peak = max(peak, abs(y))
        return peak

    assert abs(measure_amp(fc) - math.sqrt(0.5)) < 0.02
    assert measure_amp(400.0) < 0.05
