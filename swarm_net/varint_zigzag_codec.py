"""LEB128 unsigned varint and Protobuf ZigZag signed-integer telemetry codec."""

from __future__ import annotations

MAX_VARINT64_BYTES = 10
_U64_MASK = (1 << 64) - 1
_I64_MIN = -(1 << 63)
_I64_MAX = (1 << 63) - 1


class TruncatedStreamError(ValueError):
    """Raised when a varint byte stream ends before termination."""


class VarintOverflowError(ValueError):
    """Raised when a varint exceeds 64-bit bounds."""


def encode_varint_u64(value: int) -> bytes:
    if value < 0 or value > _U64_MASK:
        raise VarintOverflowError("u64 value out of range")
    out = bytearray()
    while True:
        byte = value & 0x7F
        value >>= 7
        if value:
            byte |= 0x80
        out.append(byte)
        if not value:
            return bytes(out)


def decode_varint_u64(data: bytes | bytearray | memoryview) -> tuple[int, int]:
    result = 0
    for idx, byte in enumerate(data):
        if idx >= MAX_VARINT64_BYTES or (idx == MAX_VARINT64_BYTES - 1 and byte > 0x01):
            raise VarintOverflowError("varint exceeds 64-bit limit")
        result |= (byte & 0x7F) << (idx * 7)
        if not (byte & 0x80):
            return result, idx + 1
    raise TruncatedStreamError("truncated varint stream")


def encode_zigzag_i64(value: int) -> int:
    if value < _I64_MIN or value > _I64_MAX:
        raise VarintOverflowError("i64 value out of range")
    return ((value << 1) ^ (-1 if value < 0 else 0)) & _U64_MASK


def decode_zigzag_u64(encoded: int) -> int:
    if encoded < 0 or encoded > _U64_MASK:
        raise VarintOverflowError("u64 value out of range")
    return (encoded >> 1) ^ -(encoded & 1)


def encode_signed_varint(value: int) -> bytes:
    return encode_varint_u64(encode_zigzag_i64(value))


def decode_signed_varint(data: bytes | bytearray | memoryview) -> tuple[int, int]:
    raw, used = decode_varint_u64(data)
    return decode_zigzag_u64(raw), used
