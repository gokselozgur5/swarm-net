"""Unit tests for the Python PackBits telemetry codec."""

import pytest

from swarm_net.rle_telemetry_codec import (
    RleDecodeError,
    decode_packbits,
    encode_packbits,
)


def test_roundtrip_empty_and_mixed_grid():
    assert encode_packbits(b"") == b""
    assert decode_packbits(b"", 16) == b""
    grid = bytearray(200)
    grid[10:15] = b"\x01\x02\x03\x04\x05"
    raw = bytes(grid)
    encoded = encode_packbits(raw)
    assert len(encoded) < len(raw)
    assert decode_packbits(encoded, 256) == raw


def test_rejects_truncated_and_bomb_payloads():
    with pytest.raises(RleDecodeError):
        decode_packbits(b"\x03\x01\x02", 16)
    with pytest.raises(RleDecodeError):
        decode_packbits(b"\xff", 16)
    bomb = encode_packbits(b"\xaa" * 64)
    with pytest.raises(RleDecodeError):
        decode_packbits(bomb, 32)


def test_ignores_nop_header():
    assert decode_packbits(b"\x80\x00\x2a", 8) == b"\x2a"
