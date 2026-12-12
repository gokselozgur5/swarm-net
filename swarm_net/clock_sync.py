"""Swarm NTP/PTP-style clock offset, outlier filter, and linear drift estimator."""

from __future__ import annotations

from dataclasses import dataclass
import math
import statistics
from typing import Iterable, List, Optional, Sequence, Tuple

DEFAULT_MAD_SIGMA = 3.5
DEFAULT_MAX_HISTORY = 64
DEFAULT_MIN_MAD_FLOOR_S = 1e-4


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
    min_mad_floor_s: float = DEFAULT_MIN_MAD_FLOOR_S
    max_skew_ppm: float = 500.0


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
    if not (math.isfinite(config.min_mad_floor_s) and config.min_mad_floor_s >= 0.0):
        raise ValueError("min_mad_floor_s must be finite and non-negative")
    if not (math.isfinite(config.max_skew_ppm) and config.max_skew_ppm > 0.0):
        raise ValueError("max_skew_ppm must be finite and positive")


def validate_exchange(exchange: SyncExchange) -> None:
    """Validate finiteness and causality of a four-timestamp NTP/PTP exchange."""
    t1 = _require_finite(exchange.t1, "t1")
    t2 = _require_finite(exchange.t2, "t2")
    t3 = _require_finite(exchange.t3, "t3")
    t4 = _require_finite(exchange.t4, "t4")
    if t4 < t1:
        raise ValueError("t4 must be >= t1")
    if t3 < t2:
        raise ValueError("t3 must be >= t2")
    if (t4 - t1) < (t3 - t2):
        raise ValueError("round-trip delay cannot be negative")


def compute_rtt_s(exchange: SyncExchange) -> float:
    """Compute symmetric round-trip network delay in seconds."""
    validate_exchange(exchange)
    return (exchange.t4 - exchange.t1) - (exchange.t3 - exchange.t2)


def compute_offset_s(exchange: SyncExchange) -> float:
    """Compute clock offset (t_swarm - t_local) in seconds."""
    validate_exchange(exchange)
    return 0.5 * ((exchange.t2 - exchange.t1) + (exchange.t3 - exchange.t4))


def exchange_to_sample(exchange: SyncExchange) -> ClockSample:
    """Convert a validated four-timestamp exchange into a ClockSample."""
    rtt_s = compute_rtt_s(exchange)
    offset_s = 0.5 * ((exchange.t2 - exchange.t1) + (exchange.t3 - exchange.t4))
    t_local = 0.5 * (exchange.t1 + exchange.t4)
    return ClockSample(
        t_local=t_local,
        offset_s=offset_s,
        rtt_s=rtt_s,
        peer_id=exchange.peer_id,
    )


def validate_sample(sample: ClockSample) -> None:
    """Validate finiteness and non-negative RTT of a ClockSample."""
    _require_finite(sample.t_local, "t_local")
    _require_finite(sample.offset_s, "offset_s")
    if not (math.isfinite(sample.rtt_s) and sample.rtt_s >= 0.0):
        raise ValueError("rtt_s must be finite and non-negative")


def reject_outliers(
    samples: Iterable[ClockSample],
    max_rtt_s: Optional[float] = None,
    mad_sigma: float = DEFAULT_MAD_SIGMA,
    min_mad_floor_s: float = DEFAULT_MIN_MAD_FLOOR_S,
) -> Tuple[List[ClockSample], List[ClockSample]]:
    """Filter samples by RTT gate and MAD z-score; return (inliers, rejected)."""
    if max_rtt_s is not None and not (math.isfinite(max_rtt_s) and max_rtt_s >= 0.0):
        raise ValueError("max_rtt_s must be finite and non-negative")
    if not (math.isfinite(mad_sigma) and mad_sigma > 0.0):
        raise ValueError("mad_sigma must be finite and positive")
    if not (math.isfinite(min_mad_floor_s) and min_mad_floor_s >= 0.0):
        raise ValueError("min_mad_floor_s must be finite and non-negative")
    candidates: List[ClockSample] = []
    rejected: List[ClockSample] = []
    for sample in samples:
        validate_sample(sample)
        if max_rtt_s is not None and sample.rtt_s > max_rtt_s:
            rejected.append(sample)
        else:
            candidates.append(sample)
    if len(candidates) < 3:
        return candidates, rejected
    med = statistics.median(s.offset_s for s in candidates)
    mad = statistics.median(abs(s.offset_s - med) for s in candidates)
    scale = max(mad / 0.6744897501960817, min_mad_floor_s)
    inliers: List[ClockSample] = []
    for sample in candidates:
        diff = abs(sample.offset_s - med)
        is_inlier = diff == 0.0 if scale == 0.0 else (diff / scale) <= mad_sigma
        (inliers if is_inlier else rejected).append(sample)
    return inliers, rejected


def estimate_skew_drift(
    samples: Sequence[ClockSample],
    config: Optional[ClockFilterConfig] = None,
) -> SkewEstimate:
    """Reject outliers and fit a linear offset-plus-drift model anchored at latest t_local."""
    cfg = config or ClockFilterConfig()
    validate_filter_config(cfg)
    inliers, rejected = reject_outliers(
        samples,
        max_rtt_s=cfg.max_rtt_s,
        mad_sigma=cfg.mad_sigma,
        min_mad_floor_s=cfg.min_mad_floor_s,
    )
    if not inliers:
        raise ValueError("no valid inlier clock samples available")
    ordered = sorted(inliers, key=lambda s: s.t_local)
    anchor = ordered[-1].t_local
    xs = [s.t_local - anchor for s in ordered]
    ys = [s.offset_s for s in ordered]
    x_mean = statistics.fmean(xs)
    y_mean = statistics.fmean(ys)
    s_xx = sum((x - x_mean) ** 2 for x in xs)
    if len(ordered) >= cfg.min_samples_for_drift and s_xx > 0.0:
        drift_rate = sum((x - x_mean) * (y - y_mean) for x, y in zip(xs, ys)) / s_xx
        limit = cfg.max_skew_ppm * 1e-6
        if drift_rate > limit:
            drift_rate = limit
        elif drift_rate < -limit:
            drift_rate = -limit
        offset_s = y_mean - drift_rate * x_mean
    else:
        drift_rate = 0.0
        offset_s = y_mean
    rms = math.sqrt(statistics.fmean((y - (offset_s + drift_rate * x)) ** 2 for x, y in zip(xs, ys)))
    return SkewEstimate(
        anchor_local_s=anchor,
        offset_s=offset_s,
        drift_rate=drift_rate,
        skew_ppm=drift_rate * 1e6,
        residual_rms_s=rms,
        sample_count=len(ordered),
        rejected_count=len(rejected),
    )


def offset_at(estimate: SkewEstimate, t_local: float) -> float:
    """Evaluate predicted clock offset (t_swarm - t_local) at local time t_local."""
    t_loc = _require_finite(t_local, "t_local")
    return estimate.offset_s + estimate.drift_rate * (t_loc - estimate.anchor_local_s)


def local_to_swarm(estimate: SkewEstimate, t_local: float) -> float:
    """Convert a local timestamp to the synchronized swarm epoch."""
    t_loc = _require_finite(t_local, "t_local")
    return t_loc + offset_at(estimate, t_loc)


def swarm_to_local(estimate: SkewEstimate, t_swarm: float) -> float:
    """Convert a synchronized swarm epoch timestamp back to local time."""
    t_sw = _require_finite(t_swarm, "t_swarm")
    denom = 1.0 + estimate.drift_rate
    if denom <= 0.0:
        raise ValueError("drift_rate <= -1.0 is non-invertible")
    return (t_sw - estimate.offset_s + estimate.drift_rate * estimate.anchor_local_s) / denom


class SwarmClock:
    """Bounded-history clock synchronization filter and swarm epoch converter."""

    def __init__(self, config: Optional[ClockFilterConfig] = None) -> None:
        self.config = config or ClockFilterConfig()
        validate_filter_config(self.config)
        self._samples: List[ClockSample] = []
        self._estimate: Optional[SkewEstimate] = None

    @property
    def estimate(self) -> Optional[SkewEstimate]:
        """Return the latest valid SkewEstimate, or None before synchronization."""
        return self._estimate

    @property
    def samples(self) -> Tuple[ClockSample, ...]:
        """Return buffered ClockSample history."""
        return tuple(self._samples)

    def add_sample(self, sample: ClockSample) -> Optional[SkewEstimate]:
        """Record a ClockSample and refresh the skew/drift estimate when inliers exist."""
        validate_sample(sample)
        self._samples.append(sample)
        if len(self._samples) > self.config.max_history:
            self._samples = self._samples[-self.config.max_history :]
        inliers, _ = reject_outliers(
            self._samples,
            self.config.max_rtt_s,
            self.config.mad_sigma,
            self.config.min_mad_floor_s,
        )
        if inliers:
            self._estimate = estimate_skew_drift(self._samples, self.config)
        return self._estimate

    def ingest_exchange(self, exchange: SyncExchange) -> Optional[SkewEstimate]:
        """Convert a four-timestamp exchange and update the clock filter."""
        return self.add_sample(exchange_to_sample(exchange))

    def to_swarm(self, t_local: float) -> float:
        """Convert local time to synchronized swarm epoch using current estimate."""
        if self._estimate is None:
            raise ValueError("clock has no synchronized estimate yet")
        return local_to_swarm(self._estimate, t_local)

    def to_local(self, t_swarm: float) -> float:
        """Convert synchronized swarm epoch back to local time."""
        if self._estimate is None:
            raise ValueError("clock has no synchronized estimate yet")
        return swarm_to_local(self._estimate, t_swarm)
