"""Unit tests for swarm_net.delta_time_codec."""

import pytest

from swarm_net.delta_time_codec import (
    I64_MAX,
    I64_MIN,
    EncodedDeltaSeries,
    decode,
    encode,
)


def test_roundtrip_empty_and_single() -> None:
    assert decode(encode([])) == []
    assert decode(encode([42])) == [42]


def test_roundtrip_constant_rate_timestamps() -> None:
    ts = [1000, 1020, 1040, 1060, 1080]
    enc = encode(ts)
    assert enc.base == 1000
    assert enc.first_delta == 20
    assert enc.dod_values == [0, 0, 0]
    assert decode(enc) == ts


def test_roundtrip_jittered_and_negative_deltas() -> None:
    vals = [100, 110, 115, 115, 90, 130]
    assert decode(encode(vals)) == vals


def test_rejects_overflow_and_corrupt_length() -> None:
    with pytest.raises(OverflowError):
        encode([I64_MIN, I64_MAX])
    bad = EncodedDeltaSeries(count=4, base=10, first_delta=5, dod_values=[0])
    with pytest.raises(ValueError):
        decode(bad)
