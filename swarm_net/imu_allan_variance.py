"""Overlapping Allan variance and deviation analyzer for IMU noise."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence


@dataclass(frozen=True)
class AllanVarianceResult:
    """Result of an overlapping Allan variance sweep."""

    cluster_sizes: list[int]
    taus_s: list[float]
    allan_variances: list[float]
    allan_deviations: list[float]


def compute_overlapping_allan_variance(
    samples: Sequence[float],
    sample_rate_hz: float,
    cluster_sizes: Sequence[int] | None = None,
) -> AllanVarianceResult:
    """Compute overlapping Allan variance and deviation across cluster sizes."""
    if not math.isfinite(sample_rate_hz) or sample_rate_hz <= 0.0:
        raise ValueError(f"sample_rate_hz must be finite and > 0, got {sample_rate_hz}")
    n = len(samples)
    if n < 3:
        raise ValueError(f"at least 3 samples required, got {n}")
    for idx, val in enumerate(samples):
        if not math.isfinite(val):
            raise ValueError(f"non-finite sample at index {idx}: {val}")

    max_m = (n - 1) // 2
    prefix = [0.0] * (n + 1)
    for i, s in enumerate(samples):
        prefix[i + 1] = prefix[i] + float(s)

    if cluster_sizes is not None:
        m_list = [int(m) for m in cluster_sizes if 1 <= int(m) <= max_m]
    else:
        m_list = []
        m = 1
        while m <= max_m:
            m_list.append(m)
            m *= 2

    taus_s: list[float] = []
    allan_variances: list[float] = []
    allan_deviations: list[float] = []
    for m in m_list:
        count = n - 2 * m
        sum_sq = 0.0
        for i in range(count):
            y1 = (prefix[i + m] - prefix[i]) / m
            y2 = (prefix[i + 2 * m] - prefix[i + m]) / m
            diff = y2 - y1
            sum_sq += diff * diff
        avar = sum_sq / (2.0 * count)
        taus_s.append(m / sample_rate_hz)
        allan_variances.append(avar)
        allan_deviations.append(math.sqrt(avar))

    return AllanVarianceResult(
        cluster_sizes=m_list,
        taus_s=taus_s,
        allan_variances=allan_variances,
        allan_deviations=allan_deviations,
    )
