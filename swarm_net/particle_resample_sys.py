"""Deterministic low-variance systematic particle filter resampler."""

from dataclasses import dataclass
import math
from typing import Sequence


@dataclass(frozen=True)
class ResampleResult:
    """Output of systematic resampling and ESS evaluation."""

    indices: list[int]
    normalized_weights: list[float]
    ess: float


def validate_weights(weights: Sequence[float]) -> float:
    """Validate particle weights and return their positive finite sum."""
    if not weights:
        raise ValueError("weights must not be empty")
    total = 0.0
    for w in weights:
        if not math.isfinite(w) or w < 0.0:
            raise ValueError("weights must be finite and non-negative")
        total += w
    if total <= 0.0 or not math.isfinite(total):
        raise ValueError("weight sum must be positive and finite")
    return total


def systematic_resample(weights: Sequence[float], offset: float = 0.5) -> ResampleResult:
    """Normalize weights, compute ESS, and draw systematic particle indices."""
    if not math.isfinite(offset) or not (0.0 <= offset < 1.0):
        raise ValueError("offset must be finite and in [0, 1)")
    total = validate_weights(weights)
    n = len(weights)
    inv_total = 1.0 / total
    normalized = [w * inv_total for w in weights]
    ess = 1.0 / sum(w * w for w in normalized)
    whole = math.floor(ess)
    nxt = whole + 1.0
    if 0.0 < nxt - ess <= 1e-9:
        ess = nxt
    step = 1.0 / n
    indices: list[int] = []
    cumsum = normalized[0]
    i = 0
    for k in range(n):
        u = (k + offset) * step
        while u > cumsum and i + 1 < n:
            i += 1
            cumsum += normalized[i]
        indices.append(i)
    return ResampleResult(indices=indices, normalized_weights=normalized, ess=ess)
