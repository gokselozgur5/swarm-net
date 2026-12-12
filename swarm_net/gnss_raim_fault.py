"""GNSS RAIM pseudorange residual fault detection and exclusion."""

from dataclasses import dataclass
from enum import Enum
import math
from typing import Optional, Sequence


class RaimStatus(str, Enum):
    CLEAN = "clean"
    FAULT_DETECTED = "fault_detected"
    UNRECOVERABLE = "unrecoverable"
    INSUFFICIENT_SATS = "insufficient_sats"


@dataclass(frozen=True)
class RaimConfig:
    threshold: float = 5.0
    min_sats: int = 5


@dataclass(frozen=True)
class RaimResult:
    status: RaimStatus
    sse: float
    test_statistic: float
    excluded_prn: Optional[int] = None
    max_residual_prn: Optional[int] = None


def _test_stat(sse: float, n: int) -> float:
    return math.sqrt(sse / max(n - 4, 1))


def detect_and_exclude(
    prns: Sequence[int],
    residuals: Sequence[float],
    cfg: RaimConfig = RaimConfig(),
) -> RaimResult:
    """Run RAIM residual fault detection and single-satellite exclusion."""
    if not math.isfinite(cfg.min_sats):
        return RaimResult(RaimStatus.INSUFFICIENT_SATS, 0.0, 0.0)
    if len(prns) != len(residuals) or len(prns) < cfg.min_sats or cfg.min_sats < 5:
        return RaimResult(RaimStatus.INSUFFICIENT_SATS, 0.0, 0.0)
    if not math.isfinite(cfg.threshold) or cfg.threshold <= 0.0 or any(not math.isfinite(r) for r in residuals):
        return RaimResult(RaimStatus.UNRECOVERABLE, 0.0, 0.0)
    n = len(residuals)
    sse = sum(r * r for r in residuals)
    stat = _test_stat(sse, n)
    max_idx = max(range(n), key=lambda i: abs(residuals[i]))
    max_prn = prns[max_idx]
    if stat <= cfg.threshold:
        return RaimResult(RaimStatus.CLEAN, sse, stat, None, max_prn)
    sub_sse = sum(r * r for i, r in enumerate(residuals) if i != max_idx)
    if n - 1 >= 5 and _test_stat(sub_sse, n - 1) <= cfg.threshold:
        return RaimResult(RaimStatus.FAULT_DETECTED, sse, stat, max_prn, max_prn)
    return RaimResult(RaimStatus.UNRECOVERABLE, sse, stat, None, max_prn)
