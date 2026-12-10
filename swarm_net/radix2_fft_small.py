"""In-place iterative Cooley-Tukey radix-2 FFT and rotor vibration peak detector."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class PeakFrequency:
    bin_index: int
    frequency_hz: float
    magnitude: float


def _validate_fft_input(buf: list[complex]) -> None:
    if not buf:
        raise ValueError("input buffer must not be empty")
    n = len(buf)
    if n & (n - 1) != 0:
        raise ValueError("input length must be a power of two")
    if any(not (math.isfinite(c.real) and math.isfinite(c.imag)) for c in buf):
        raise ValueError("input buffer contains non-finite values")


def fft_in_place(buf: list[complex], inverse: bool = False) -> None:
    """Compute in-place radix-2 Cooley-Tukey FFT (or IFFT when inverse=True)."""
    _validate_fft_input(buf)
    n = len(buf)
    j = 0
    for i in range(1, n):
        bit = n >> 1
        while j & bit:
            j ^= bit
            bit >>= 1
        j ^= bit
        if i < j:
            buf[i], buf[j] = buf[j], buf[i]

    sign = 1.0 if inverse else -1.0
    length = 2
    while length <= n:
        half = length // 2
        angle = sign * 2.0 * math.pi / length
        wlen = complex(math.cos(angle), math.sin(angle))
        for start in range(0, n, length):
            w = 1.0 + 0.0j
            for k in range(half):
                u = buf[start + k]
                v = w * buf[start + k + half]
                buf[start + k] = u + v
                buf[start + k + half] = u - v
                w *= wlen
        length *= 2

    if inverse:
        inv_n = 1.0 / n
        for i in range(n):
            buf[i] *= inv_n


def detect_peak_frequency(samples: list[float], sample_rate_hz: float) -> PeakFrequency:
    """Detect dominant frequency in real samples using a Hann window and radix-2 FFT."""
    if not math.isfinite(sample_rate_hz) or sample_rate_hz <= 0.0:
        raise ValueError("sample_rate_hz must be finite and positive")
    if any(not math.isfinite(x) for x in samples):
        raise ValueError("samples contain non-finite values")
    n = len(samples)
    buf = [
        complex(
            x * (0.5 * (1.0 - math.cos(2.0 * math.pi * i / (n - 1))) if n > 1 else 1.0),
            0.0,
        )
        for i, x in enumerate(samples)
    ]
    fft_in_place(buf, inverse=False)
    best_bin = 0
    best_mag = -1.0
    for i in range(n // 2 + 1):
        mag = abs(buf[i])
        if mag > best_mag:
            best_mag = mag
            best_bin = i
    return PeakFrequency(
        bin_index=best_bin,
        frequency_hz=best_bin * sample_rate_hz / n,
        magnitude=best_mag,
    )
