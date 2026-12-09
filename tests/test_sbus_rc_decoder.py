"""Unit tests for 25-byte S.BUS RC frame decoder and encoder."""

import pytest

from swarm_net.sbus_rc_decoder import (
    SBUS_FOOTER,
    SBUS_HEADER,
    SbusFrame,
    decode_sbus,
    encode_sbus,
)


def test_roundtrip_channels_and_flags() -> None:
    frame = SbusFrame(
        channels=[
            172, 992, 1811, 1000, 0, 2047, 512, 1024,
            1500, 250, 750, 1250, 1750, 2000, 100, 1900,
        ],
        ch17=True,
        ch18=False,
        frame_lost=True,
        failsafe=True,
    )
    encoded = encode_sbus(frame)
    assert len(encoded) == 25
    assert encoded[0] == SBUS_HEADER
    assert encoded[24] == SBUS_FOOTER
    assert decode_sbus(encoded) == frame


def test_rejects_invalid_frames_and_channels() -> None:
    with pytest.raises(ValueError, match="Expected 25 bytes"):
        decode_sbus(b"\x00" * 24)
    bad_hdr = bytearray(25)
    bad_hdr[0] = 0xAA
    with pytest.raises(ValueError, match="Invalid S.BUS header"):
        decode_sbus(bytes(bad_hdr))
    bad_ftr = bytearray(25)
    bad_ftr[0] = SBUS_HEADER
    bad_ftr[24] = 0x01
    with pytest.raises(ValueError, match="Invalid S.BUS footer"):
        decode_sbus(bytes(bad_ftr))
    with pytest.raises(ValueError, match="out of range"):
        encode_sbus(SbusFrame(channels=[992] * 15 + [2048]))
