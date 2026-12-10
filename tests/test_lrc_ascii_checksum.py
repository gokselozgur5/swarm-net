"""Unit tests for swarm_net.lrc_ascii_checksum."""

import pytest

from swarm_net.lrc_ascii_checksum import (
    LrcError,
    append_lrc,
    compute_lrc,
    encode_ascii_frame,
    verify_ascii_frame,
    verify_lrc,
)


def test_compute_and_verify_modbus_lrc() -> None:
    data = bytes([0x01, 0x03, 0x00, 0x00, 0x00, 0x0A])
    assert compute_lrc(data) == 0xF2
    framed = append_lrc(data)
    assert verify_lrc(framed) == data


def test_encode_and_verify_ascii_roundtrip() -> None:
    data = bytes([0x11, 0x03, 0x00, 0x6B, 0x00, 0x03])
    hex_frame = encode_ascii_frame(data)
    assert hex_frame == "1103006B00037E"
    assert verify_ascii_frame(hex_frame) == data
    assert verify_ascii_frame(b"1103006b00037e") == data


def test_rejects_invalid_inputs_and_mismatches() -> None:
    with pytest.raises(LrcError):
        compute_lrc(b"")
    with pytest.raises(LrcError):
        verify_lrc(b"\x01")
    with pytest.raises(LrcError):
        verify_lrc(b"\x01\x00")
    with pytest.raises(LrcError):
        verify_ascii_frame("110")
    with pytest.raises(LrcError):
        verify_ascii_frame("11")
    with pytest.raises(LrcError):
        verify_ascii_frame("11ZZ")
