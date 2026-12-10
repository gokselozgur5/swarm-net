"""Consistent Overhead Byte Stuffing (COBS) serial telemetry codec."""

from __future__ import annotations

COBS_MAX_BLOCK_LEN = 254


class CobsError(ValueError):
    """Raised when COBS encoding or decoding encounters a malformed frame."""


def encode_cobs(payload: bytes, *, append_delimiter: bool = True) -> bytes:
    """Encode raw telemetry bytes into a zero-free COBS frame."""
    out = bytearray([0])
    code_idx = 0
    code = 1
    for byte in payload:
        if byte == 0:
            out[code_idx] = code
            code_idx = len(out)
            out.append(0)
            code = 1
        else:
            out.append(byte)
            code += 1
            if code == COBS_MAX_BLOCK_LEN + 1:
                out[code_idx] = code
                code_idx = len(out)
                out.append(0)
                code = 1
    out[code_idx] = code
    if append_delimiter:
        out.append(0)
    return bytes(out)


def decode_cobs(frame: bytes) -> bytes:
    """Decode a COBS-encoded frame (with optional trailing 0x00 delimiter)."""
    zero_pos = frame.find(0)
    if zero_pos != -1:
        if zero_pos + 1 != len(frame):
            raise CobsError("trailing bytes after delimiter")
        encoded = frame[:zero_pos]
    else:
        encoded = frame
    if not encoded:
        raise CobsError("empty encoded frame")
    out = bytearray()
    idx = 0
    while idx < len(encoded):
        code = encoded[idx]
        idx += 1
        data_len = code - 1
        if idx + data_len > len(encoded):
            raise CobsError("truncated code block")
        out.extend(encoded[idx : idx + data_len])
        idx += data_len
        if code < COBS_MAX_BLOCK_LEN + 1 and idx < len(encoded):
            out.append(0)
    return bytes(out)
