"""Lossless delta-varint and ZigZag telemetry frame compressor and decompressor."""

from __future__ import annotations

from dataclasses import dataclass
import math
import struct
from typing import Sequence
import zlib

FRAME_MAGIC = b"SWTC"
FRAME_VERSION = 1
FRAME_FLAGS_NONE = 0
HEADER_SIZE = 6
CRC_SIZE = 4
RAW_BYTES_PER_SAMPLE = 64
MAX_VARINT_BYTES = 11
_CHANNEL_COUNT = 8


def _require_positive_finite(value: float, name: str) -> float:
    """Validate that a floating-point parameter is finite and strictly positive."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"{name} must be a real number")
    val = float(value)
    if not math.isfinite(val) or val <= 0.0:
        raise ValueError(f"{name} must be finite and > 0")
    return val


@dataclass(frozen=True)
class QuantizationConfig:
    """Quantization step sizes for position, velocity, and battery channels."""

    pos_step_m: float = 0.001
    vel_step_mps: float = 0.001
    battery_step_pct: float = 0.01

    def __post_init__(self) -> None:
        _require_positive_finite(self.pos_step_m, "pos_step_m")
        _require_positive_finite(self.vel_step_mps, "vel_step_mps")
        _require_positive_finite(self.battery_step_pct, "battery_step_pct")

