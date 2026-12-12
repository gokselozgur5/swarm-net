"""Q1.15 signed 16-bit saturating fixed-point arithmetic for FPU-less DSP."""

from __future__ import annotations

import math

Q15_MIN = -32768
Q15_MAX = 32767
Q15_SCALE = 32768.0


def clamp_q15(val: int) -> int:
    """Clamps an integer to the signed 16-bit Q1.15 range."""
    return max(Q15_MIN, min(Q15_MAX, val))


def float_to_q15(val: float) -> int:
    """Converts a finite float to Q1.15 with saturation, rejecting NaN/Inf."""
    if not math.isfinite(val):
        raise ValueError("Q1.15 input must be finite")
    scaled = val * Q15_SCALE
    if scaled >= 0:
        rounded = math.floor(scaled + 0.5)
    else:
        rounded = -math.floor(-scaled + 0.5)
    return clamp_q15(int(rounded))


def q15_to_float(raw: int) -> float:
    """Converts a raw Q1.15 integer back to float."""
    return float(clamp_q15(raw)) / Q15_SCALE


def q15_add(a: int, b: int) -> int:
    """Saturating Q1.15 addition."""
    return clamp_q15(a + b)


def q15_sub(a: int, b: int) -> int:
    """Saturating Q1.15 subtraction."""
    return clamp_q15(a - b)


def q15_mul(a: int, b: int) -> int:
    """Saturating Q1.15 multiplication with round-half-up."""
    prod = a * b + (1 << 14)
    return clamp_q15(prod >> 15)


def q15_mac(acc: int, a: int, b: int) -> int:
    """Saturating multiply-accumulate: acc + (a * b)."""
    return q15_add(acc, q15_mul(a, b))
