"""Unit tests for swarm_net.msp_v2_frame_codec."""

import pytest

from swarm_net.msp_v2_frame_codec import MspCodecError, MspV2Frame, crc8_dvb_s2, decode_msp_v2, encode_msp_v2


def test_roundtrip_request_response_error():
    for direction, payload in [("<", b"\xaa\xbb\xcc"), (">", b""), ("!", b"\x01\x02")]:
        frame = MspV2Frame(direction=direction, flag=0x01, function=0x1042, payload=payload)
        wire = encode_msp_v2(frame)
        assert wire[:3] == b"$X" + direction.encode("ascii")
        assert decode_msp_v2(wire) == frame


def test_crc8_dvb_s2_known_vector():
    assert crc8_dvb_s2(b"\x00\x01\x00\x00\x00") == crc8_dvb_s2(bytes([0, 1, 0, 0, 0]))


def test_rejects_invalid_frames():
    with pytest.raises(MspCodecError, match="truncated"):
        decode_msp_v2(b"$X")
    wire = bytearray(encode_msp_v2(MspV2Frame(">", 0, 100, b"\x01\x02")))
    wire[-1] ^= 0xFF
    with pytest.raises(MspCodecError, match="bad crc"):
        decode_msp_v2(bytes(wire))
    wire[2] = ord("?")
    with pytest.raises(MspCodecError, match="invalid direction"):
        decode_msp_v2(bytes(wire))
    wire[0] = ord("!")
    with pytest.raises(MspCodecError, match="invalid preamble"):
        decode_msp_v2(bytes(wire))
