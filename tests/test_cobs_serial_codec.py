"""Unit tests for COBS serial telemetry codec."""

from __future__ import annotations

import pytest

from swarm_net.cobs_serial_codec import CobsError, decode_cobs, encode_cobs


@pytest.mark.parametrize(
    "payload",
    [b"", b"\x00", b"\x00\x00", b"\x11\x00\x22\x00\x33", bytes(range(256))],
)
def test_roundtrip_payloads(payload: bytes) -> None:
    encoded = encode_cobs(payload)
    assert encoded.endswith(b"\x00")
    assert 0 not in encoded[:-1]
    assert decode_cobs(encoded) == payload


def test_254_byte_block_split() -> None:
    payload = b"\x5a" * 300
    encoded = encode_cobs(payload, append_delimiter=False)
    assert 0 not in encoded
    assert decode_cobs(encoded) == payload


@pytest.mark.parametrize(
    "bad_frame",
    [b"", b"\x00", b"\x02\x11\x00\x01", b"\x04\x11\x22"],
)
def test_rejects_malformed_frames(bad_frame: bytes) -> None:
    with pytest.raises(CobsError):
        decode_cobs(bad_frame)
