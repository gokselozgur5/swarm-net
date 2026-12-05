"""Unit tests for lossless delta-varint and ZigZag telemetry compression."""

import pytest

from swarm_net.telemetry_compress import (
    decode_svarint,
    decode_uvarint,
    encode_svarint,
    encode_uvarint,
    zigzag_decode,
    zigzag_encode,
)


def test_zigzag_and_varint_roundtrips() -> None:
    values = [0, -1, 1, -2, 2, -127, 127, -128, 128, -65535, 65535, -(2**62), 2**62 - 1]
    assert [zigzag_encode(v) for v in [0, -1, 1, -2, 2]] == [0, 1, 2, 3, 4]
    for value in values:
        encoded = zigzag_encode(value)
        assert zigzag_decode(encoded) == value
        buf = encode_svarint(value)
        decoded, next_offset = decode_svarint(buf, 0)
        assert decoded == value
        assert next_offset == len(buf)


def test_uvarint_errors_and_offsets() -> None:
    packed = encode_uvarint(0) + encode_uvarint(300) + encode_svarint(-42)
    v0, off = decode_uvarint(packed, 0)
    v1, off = decode_uvarint(packed, off)
    v2, off = decode_svarint(packed, off)
    assert (v0, v1, v2, off) == (0, 300, -42, len(packed))
    with pytest.raises(ValueError, match="truncated varint"):
        decode_uvarint(b"\x80")
    with pytest.raises(ValueError, match="maximum byte length"):
        decode_uvarint(b"\x80" * 12)
    with pytest.raises(ValueError, match=">= 0"):
        encode_uvarint(-1)
