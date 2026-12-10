"""Second-order delta-of-delta integer time-series codec for blackbox logs."""

from dataclasses import dataclass, field
from typing import List

I64_MIN = -(1 << 63)
I64_MAX = (1 << 63) - 1


def _check_i64(val: int) -> int:
    if val < I64_MIN or val > I64_MAX:
        raise OverflowError("delta_time_codec integer overflow")
    return val


@dataclass(frozen=True)
class EncodedDeltaSeries:
    """Compressed 2nd-order delta-of-delta integer series."""

    count: int = 0
    base: int = 0
    first_delta: int = 0
    dod_values: List[int] = field(default_factory=list)


def encode(values: List[int]) -> EncodedDeltaSeries:
    """Encode an integer sequence using 2nd-order delta-of-delta."""
    n = len(values)
    if n == 0:
        return EncodedDeltaSeries()
    base = _check_i64(values[0])
    if n == 1:
        return EncodedDeltaSeries(count=1, base=base)
    first_delta = _check_i64(_check_i64(values[1]) - base)
    prev_delta = first_delta
    dod_values: List[int] = []
    for i in range(2, n):
        delta = _check_i64(_check_i64(values[i]) - _check_i64(values[i - 1]))
        dod_values.append(_check_i64(delta - prev_delta))
        prev_delta = delta
    return EncodedDeltaSeries(count=n, base=base, first_delta=first_delta, dod_values=dod_values)


def decode(encoded: EncodedDeltaSeries) -> List[int]:
    """Decode an EncodedDeltaSeries back into the exact integer sequence."""
    if encoded.count == 0:
        return []
    if encoded.count == 1:
        return [_check_i64(encoded.base)]
    if len(encoded.dod_values) != encoded.count - 2:
        raise ValueError("corrupt encoded series length")
    second = _check_i64(encoded.base + encoded.first_delta)
    out = [encoded.base, second]
    prev_val, prev_delta = second, encoded.first_delta
    for dod in encoded.dod_values:
        delta = _check_i64(prev_delta + dod)
        val = _check_i64(prev_val + delta)
        out.append(val)
        prev_delta, prev_val = delta, val
    return out
