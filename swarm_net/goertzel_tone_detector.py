"""Single-bin Goertzel DFT tone detector for rotor-RPM harmonic monitoring."""

from dataclasses import dataclass
import math
from typing import Sequence


@dataclass(frozen=True)
class GoertzelConfig:
    sample_rate_hz: float
    target_freq_hz: float


@dataclass(frozen=True)
class GoertzelResult:
    power: float
    magnitude: float
    normalized_magnitude: float


def validate_config(cfg: GoertzelConfig) -> None:
    if not math.isfinite(cfg.sample_rate_hz) or cfg.sample_rate_hz <= 0.0:
        raise ValueError("sample_rate_hz must be finite and positive")
    nyquist = cfg.sample_rate_hz * 0.5
    if not math.isfinite(cfg.target_freq_hz) or cfg.target_freq_hz < 0.0 or cfg.target_freq_hz > nyquist:
        raise ValueError("target_freq_hz must be finite and within [0, nyquist]")


def validate_samples(samples: Sequence[float]) -> None:
    if len(samples) == 0:
        raise ValueError("samples must not be empty")
    if any(not math.isfinite(x) for x in samples):
        raise ValueError("samples must all be finite")


def detect_goertzel_tone(samples: Sequence[float], cfg: GoertzelConfig) -> GoertzelResult:
    """Evaluate single-bin Goertzel DFT power and magnitude for samples."""
    validate_config(cfg)
    validate_samples(samples)

    omega = 2.0 * math.pi * cfg.target_freq_hz / cfg.sample_rate_hz
    coeff = 2.0 * math.cos(omega)
    s_prev = 0.0
    s_prev2 = 0.0
    for x in samples:
        s = x + coeff * s_prev - s_prev2
        s_prev2 = s_prev
        s_prev = s

    power = max(0.0, s_prev * s_prev + s_prev2 * s_prev2 - coeff * s_prev * s_prev2)
    magnitude = math.sqrt(power)
    normalized_magnitude = (2.0 * magnitude) / float(len(samples))
    return GoertzelResult(
        power=power,
        magnitude=magnitude,
        normalized_magnitude=normalized_magnitude,
    )
