"""Longitudinal Redundancy Check (LRC) and Modbus/ASCII hex-frame verifier."""

from __future__ import annotations


class LrcError(ValueError):
    """Raised when LRC computation or ASCII hex-frame verification fails."""


def compute_lrc(data: bytes) -> int:
    """Compute the 8-bit two's-complement Longitudinal Redundancy Check (LRC)."""
    if not data:
        raise LrcError("Payload must not be empty")
    return ((-sum(data)) & 0xFF)


def append_lrc(data: bytes) -> bytes:
    """Append the LRC byte to raw payload bytes."""
    return data + bytes([compute_lrc(data)])


def verify_lrc(frame: bytes) -> bytes:
    """Verify a raw frame whose last byte is the LRC checksum."""
    if len(frame) < 2:
        raise LrcError("Frame too short to contain payload and LRC")
    payload, actual = frame[:-1], frame[-1]
    expected = compute_lrc(payload)
    if expected != actual:
        raise LrcError(f"LRC mismatch: expected 0x{expected:02X}, got 0x{actual:02X}")
    return payload


def encode_ascii_frame(data: bytes) -> str:
    """Encode payload bytes with appended LRC as uppercase ASCII hex."""
    return append_lrc(data).hex().upper()


def verify_ascii_frame(hex_frame: str | bytes) -> bytes:
    """Decode an ASCII hex frame, verify its LRC, and return payload bytes."""
    raw = hex_frame.decode("ascii") if isinstance(hex_frame, (bytes, bytearray)) else hex_frame
    if len(raw) % 2 != 0:
        raise LrcError("ASCII hex frame length must be even")
    if len(raw) < 4:
        raise LrcError("ASCII hex frame too short")
    try:
        frame = bytes.fromhex(raw)
    except ValueError as exc:
        raise LrcError("Invalid hex digit in ASCII frame") from exc
    return verify_lrc(frame)
