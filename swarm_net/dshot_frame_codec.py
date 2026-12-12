"""16-bit DShot digital ESC protocol frame encoder, decoder, and CRC verifier."""

from dataclasses import dataclass
import math

DSHOT_MAX_THROTTLE = 2047
DSHOT_MIN_ARMED_THROTTLE = 48


@dataclass(frozen=True)
class DShotFrame:
    """Decoded 16-bit DShot frame payload."""

    throttle: int
    telemetry: bool
    crc: int


def compute_crc(payload_12bit: int) -> int:
    """Compute 4-bit XOR checksum over the 12-bit DShot payload."""
    p = payload_12bit & 0x0FFF
    return (p ^ (p >> 4) ^ (p >> 8)) & 0x0F


def encode_dshot_frame(throttle: int, telemetry: bool = False) -> int:
    """Encode 11-bit throttle and telemetry bit into a 16-bit DShot frame."""
    if not isinstance(throttle, int) or isinstance(throttle, bool) or not (0 <= throttle <= DSHOT_MAX_THROTTLE):
        raise ValueError(f"throttle must be in 0..={DSHOT_MAX_THROTTLE}, got {throttle}")
    payload = (throttle << 1) | int(bool(telemetry))
    return (payload << 4) | compute_crc(payload)


def decode_dshot_frame(frame: int) -> DShotFrame:
    """Decode and verify a 16-bit DShot frame."""
    if not isinstance(frame, int) or not (0 <= frame <= 0xFFFF):
        raise ValueError(f"frame must be a 16-bit unsigned integer, got {frame}")
    payload = frame >> 4
    actual = frame & 0x0F
    expected = compute_crc(payload)
    if actual != expected:
        raise ValueError(f"CRC mismatch: expected 0x{expected:X}, got 0x{actual:X}")
    return DShotFrame(throttle=payload >> 1, telemetry=bool(payload & 1), crc=actual)


def encode_normalized_throttle(norm: float, telemetry: bool = False) -> int:
    """Map normalized throttle [0.0, 1.0] to armed DShot range [48, 2047] (0.0 -> 0)."""
    if not math.isfinite(norm) or not (0.0 <= norm <= 1.0):
        raise ValueError(f"normalized throttle must be in [0.0, 1.0], got {norm}")
    span = DSHOT_MAX_THROTTLE - DSHOT_MIN_ARMED_THROTTLE
    product = norm * span
    throttle = 0 if norm == 0.0 else DSHOT_MIN_ARMED_THROTTLE + int(math.floor(product + 0.5))
    return encode_dshot_frame(throttle, telemetry)
