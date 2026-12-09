"""MSPv2 binary frame encoder and decoder with CRC-8/DVB-S2 verification."""

from dataclasses import dataclass
import struct

_VALID_DIRECTIONS = (b"<", b">", b"!")


class MspCodecError(ValueError):
    """Raised when an MSPv2 frame fails validation."""


@dataclass(frozen=True)
class MspV2Frame:
    direction: str
    flag: int
    function: int
    payload: bytes = b""


def crc8_dvb_s2(data: bytes) -> int:
    """Compute CRC-8/DVB-S2 (polynomial 0xD5) over data."""
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
    return crc


def encode_msp_v2(frame: MspV2Frame) -> bytes:
    """Encode an MspV2Frame into MSPv2 wire bytes."""
    dir_b = frame.direction.encode("ascii")
    if dir_b not in _VALID_DIRECTIONS:
        raise MspCodecError(f"invalid direction: {frame.direction!r}")
    if len(frame.payload) > 0xFFFF:
        raise MspCodecError(f"payload too large: {len(frame.payload)}")
    body = struct.pack("<BHH", frame.flag, frame.function, len(frame.payload)) + frame.payload
    return b"$X" + dir_b + body + bytes([crc8_dvb_s2(body)])


def decode_msp_v2(raw: bytes) -> MspV2Frame:
    """Decode MSPv2 wire bytes into an MspV2Frame."""
    if len(raw) < 9:
        raise MspCodecError("truncated frame")
    if raw[:2] != b"$X":
        raise MspCodecError("invalid preamble")
    if raw[2:3] not in _VALID_DIRECTIONS:
        raise MspCodecError(f"invalid direction byte: {raw[2]:#x}")
    flag, function, payload_len = struct.unpack("<BHH", raw[3:8])
    if len(raw) < 9 + payload_len:
        raise MspCodecError("truncated payload")
    expected = crc8_dvb_s2(raw[3 : 8 + payload_len])
    actual = raw[8 + payload_len]
    if expected != actual:
        raise MspCodecError(f"bad crc: expected {expected:#x}, got {actual:#x}")
    return MspV2Frame(raw[2:3].decode("ascii"), flag, function, raw[8 : 8 + payload_len])
