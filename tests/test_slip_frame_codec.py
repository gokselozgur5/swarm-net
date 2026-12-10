"""Unit tests for the RFC 1055 SLIP frame codec."""

import pytest

from swarm_net.slip_frame_codec import (
    SLIP_END,
    SLIP_ESC,
    SLIP_ESC_END,
    SLIP_ESC_ESC,
    SlipConfig,
    SlipError,
    decode_slip,
    encode_slip,
)


def test_roundtrip_with_special_bytes() -> None:
    payload = bytes([0x01, SLIP_END, 0x42, SLIP_ESC, 0xFF])
    framed = encode_slip(payload)
    assert framed == bytes(
        [SLIP_END, 0x01, SLIP_ESC, SLIP_ESC_END, 0x42, SLIP_ESC, SLIP_ESC_ESC, 0xFF, SLIP_END]
    )
    assert decode_slip(framed) == payload


def test_empty_and_unframed_config() -> None:
    cfg = SlipConfig(leading_end=False, trailing_end=False)
    assert encode_slip(b"", cfg) == b""
    assert decode_slip(bytes([SLIP_END, SLIP_END])) == b""


def test_rejects_malformed_escapes() -> None:
    with pytest.raises(SlipError, match="invalid SLIP escape byte"):
        decode_slip(bytes([SLIP_END, SLIP_ESC, 0x00, SLIP_END]))
    with pytest.raises(SlipError, match="trailing SLIP escape byte"):
        decode_slip(bytes([SLIP_END, 0x10, SLIP_ESC]))
