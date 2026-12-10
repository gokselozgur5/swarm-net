"""4-timestamp NTP/PTP clock offset and sliding min-delay jitter filter."""

from collections import deque
from dataclasses import dataclass
import math
from typing import Optional


@dataclass(frozen=True)
class NtpSample:
    t1_originate: float
    t2_receive: float
    t3_transmit: float
    t4_destination: float


@dataclass(frozen=True)
class NtpEstimate:
    offset_sec: float
    rtt_sec: float


def compute_estimate(sample: NtpSample) -> NtpEstimate:
    """Compute 4-timestamp NTP/PTP RTT and peer clock offset."""
    vals = (sample.t1_originate, sample.t2_receive, sample.t3_transmit, sample.t4_destination)
    if not all(math.isfinite(v) for v in vals):
        raise ValueError("Timestamps must be finite")
    if sample.t4_destination < sample.t1_originate:
        raise ValueError("Local timestamps must be monotonic (t4 >= t1)")
    if sample.t3_transmit < sample.t2_receive:
        raise ValueError("Peer timestamps must be monotonic (t3 >= t2)")
    rtt_sec = (sample.t4_destination - sample.t1_originate) - (sample.t3_transmit - sample.t2_receive)
    if rtt_sec < 0.0:
        raise ValueError("Round-trip delay cannot be negative")
    offset_sec = ((sample.t2_receive - sample.t1_originate) + (sample.t3_transmit - sample.t4_destination)) * 0.5
    return NtpEstimate(offset_sec=offset_sec, rtt_sec=rtt_sec)


class MinDelayFilter:
    """Sliding min-delay jitter filter selecting the lowest-RTT estimate."""

    def __init__(self, window_size: int = 8, max_rtt_sec: float = 1.0) -> None:
        if window_size <= 0 or not math.isfinite(max_rtt_sec) or max_rtt_sec <= 0.0:
            raise ValueError("Invalid filter configuration")
        self._max_rtt_sec = max_rtt_sec
        self._window: deque[NtpEstimate] = deque(maxlen=window_size)

    def push(self, sample: NtpSample) -> Optional[NtpEstimate]:
        est = compute_estimate(sample)
        if est.rtt_sec > self._max_rtt_sec:
            return None
        self._window.append(est)
        return self.best()

    def best(self) -> Optional[NtpEstimate]:
        return min(self._window, key=lambda e: e.rtt_sec) if self._window else None
