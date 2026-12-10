"""Unit tests for radix2_fft_small."""

import math
import pytest

from swarm_net.radix2_fft_small import PeakFrequency, detect_peak_frequency, fft_in_place


def test_fft_ifft_roundtrip() -> None:
    orig = [1.0 + 0.0j, 2.0 - 1.0j, -0.5 + 0.5j, 0.0 + 3.0j]
    buf = list(orig)
    fft_in_place(buf, inverse=False)
    fft_in_place(buf, inverse=True)
    for a, b in zip(orig, buf):
        assert abs(a - b) < 1e-12


def test_detect_peak_frequency() -> None:
    fs = 64.0
    samples = [math.sin(2.0 * math.pi * 10.0 * i / fs) for i in range(64)]
    peak = detect_peak_frequency(samples, fs)
    assert isinstance(peak, PeakFrequency)
    assert peak.bin_index == 10
    assert abs(peak.frequency_hz - 10.0) < 1e-9


def test_fft_guards() -> None:
    with pytest.raises(ValueError, match="empty"):
        fft_in_place([])
    with pytest.raises(ValueError, match="power of two"):
        fft_in_place([1.0 + 0.0j, 2.0 + 0.0j, 3.0 + 0.0j])
    with pytest.raises(ValueError, match="non-finite"):
        fft_in_place([complex(float("nan"), 0.0), 1.0 + 0.0j])
    with pytest.raises(ValueError, match="sample_rate_hz"):
        detect_peak_frequency([1.0, 2.0], 0.0)
