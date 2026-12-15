"""Fixed-width bounded-range streaming histogram for UAV loop-latency telemetry."""

import math
from typing import List, Optional


class StreamingHistogram:
    """Fixed-width streaming histogram with underflow/overflow buckets and quantile queries."""

    def __init__(self, min_val: float, max_val: float, num_bins: int) -> None:
        if not math.isfinite(min_val) or not math.isfinite(max_val):
            raise ValueError("min_val and max_val must be finite")
        if min_val >= max_val:
            raise ValueError("min_val must be strictly less than max_val")
        if num_bins <= 0:
            raise ValueError("num_bins must be greater than zero")
        self.min_val = float(min_val)
        self.max_val = float(max_val)
        self.bin_width = (self.max_val - self.min_val) / num_bins
        self.bins: List[int] = [0] * num_bins
        self.underflow = 0
        self.overflow = 0
        self.total_count = 0

    def record(self, value: float) -> None:
        if not math.isfinite(value):
            raise ValueError("sample value must be finite")
        self.total_count += 1
        if value < self.min_val:
            self.underflow += 1
        elif value >= self.max_val:
            self.overflow += 1
        else:
            ratio = (value - self.min_val) / self.bin_width
            whole = math.floor(ratio)
            nxt = whole + 1.0
            if 0.0 < nxt - ratio <= 1e-9:
                ratio = nxt
            idx = min(int(math.floor(ratio)), len(self.bins) - 1)
            self.bins[idx] += 1

    def quantile(self, q: float) -> Optional[float]:
        if not math.isfinite(q) or q < 0.0 or q > 1.0 or self.total_count == 0:
            return None
        target = q * self.total_count
        cumulative = float(self.underflow)
        if target <= cumulative:
            return self.min_val
        for i, count in enumerate(self.bins):
            nxt = cumulative + count
            if target <= nxt and count > 0:
                frac = (target - cumulative) / count
                return self.min_val + (i + frac) * self.bin_width
            cumulative = nxt
        return self.max_val
