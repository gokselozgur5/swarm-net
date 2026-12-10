import math
import pytest

from swarm_net.goertzel_tone_detector import (
    GoertzelConfig,
    detect_goertzel_tone,
)


def test_detects_target_rotor_harmonic_and_rejects_off_bin() -> None:
    fs = 1000.0
    n = 200
    samples = [
        0.5 * math.sin(2.0 * math.pi * 200.0 * (i / fs))
        + 0.2 * math.sin(2.0 * math.pi * 350.0 * (i / fs))
        for i in range(n)
    ]

    on_bin = detect_goertzel_tone(samples, GoertzelConfig(sample_rate_hz=fs, target_freq_hz=200.0))
    assert math.isclose(on_bin.normalized_magnitude, 0.5, abs_tol=1e-6)

    off_bin = detect_goertzel_tone(samples, GoertzelConfig(sample_rate_hz=fs, target_freq_hz=250.0))
    assert off_bin.normalized_magnitude < 1e-6


def test_rejects_invalid_inputs() -> None:
    valid_cfg = GoertzelConfig(sample_rate_hz=1000.0, target_freq_hz=100.0)
    with pytest.raises(ValueError, match="empty"):
        detect_goertzel_tone([], valid_cfg)
    with pytest.raises(ValueError, match="finite"):
        detect_goertzel_tone([0.0, float("nan")], valid_cfg)
    with pytest.raises(ValueError, match="nyquist"):
        detect_goertzel_tone([1.0, 2.0], GoertzelConfig(sample_rate_hz=1000.0, target_freq_hz=600.0))
    with pytest.raises(ValueError, match="sample_rate_hz"):
        detect_goertzel_tone([1.0, 2.0], GoertzelConfig(sample_rate_hz=0.0, target_freq_hz=100.0))
