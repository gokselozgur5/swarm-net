"""Swarm NTP/PTP-style clock offset, outlier filter, and linear drift estimator."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable, List, Optional, Sequence, Tuple

DEFAULT_MAD_SIGMA = 3.5
DEFAULT_MAX_HISTORY = 64


@dataclass(frozen=True)
class SyncExchange:
    """Four-timestamp NTP/PTP message exchange (t1=tx, t2=rx, t3=reply_tx, t4=reply_rx)."""

    t1: float
    t2: float
    t3: float
    t4: float
    peer_id: str = ""


@dataclass(frozen=True)
class ClockSample:
    """Derived clock offset and round-trip delay sample anchored at t_local."""

    t_local: float
    offset_s: float
    rtt_s: float
    peer_id: str = ""


@dataclass(frozen=True)
class SkewEstimate:
    """Linear clock offset and skew/drift estimate at anchor_local_s."""

    anchor_local_s: float
    offset_s: float
    drift_rate: float
    skew_ppm: float
    residual_rms_s: float
    sample_count: int
    rejected_count: int


@dataclass(frozen=True)
class ClockFilterConfig:
    """Configuration for RTT gating, MAD outlier rejection, and linear drift filter."""

    max_rtt_s: Optional[float] = None
    mad_sigma: float = DEFAULT_MAD_SIGMA
    max_history: int = DEFAULT_MAX_HISTORY
    min_samples_for_drift: int = 2


def _require_finite(value: float, name: str) -> float:
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")
    return float(value)


def validate_filter_config(config: ClockFilterConfig) -> None:
    """Validate bounds for clock filter configuration parameters."""
    if config.max_rtt_s is not None and not (math.isfinite(config.max_rtt_s) and config.max_rtt_s >= 0.0):
        raise ValueError("max_rtt_s must be finite and non-negative")
    if not (math.isfinite(config.mad_sigma) and config.mad_sigma > 0.0):
        raise ValueError("mad_sigma must be finite and positive")
    if isinstance(config.max_history, bool) or not isinstance(config.max_history, int) or config.max_history < 1:
        raise ValueError("max_history must be an integer >= 1")
    if (
        isinstance(config.min_samples_for_drift, bool)
        or not isinstance(config.min_samples_for_drift, int)
        or config.min_samples_for_drift < 2
    ):
        raise ValueError("min_samples_for_drift must be an integer >= 2")
