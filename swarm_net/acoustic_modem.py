"""Acoustic FSK packet framer and codec with Doppler and timing guards."""

from __future__ import annotations

from dataclasses import dataclass
import math
import struct
from typing import Optional, Sequence

DEFAULT_SPEED_OF_SOUND_MPS = 343.0
DEFAULT_PREAMBLE = b"\xaa\xaa"
DEFAULT_SYNC_WORD = 0x2DD4
MAX_PAYLOAD_BYTES = 255


class AcousticModemError(ValueError):
    """Base error for acoustic FSK framing, guard, and decoding failures."""


class SyncWordNotFoundError(AcousticModemError):
    """Raised when the expected sync word cannot be located in a stream."""


class CrcMismatchError(AcousticModemError):
    """Raised when frame CRC-16 verification fails."""


class DopplerGuardError(AcousticModemError):
    """Raised when Doppler shift violates tone separation or speed limits."""


class SymbolDurationGuardError(AcousticModemError):
    """Raised when symbol duration violates multipath or orthogonality bounds."""


@dataclass(frozen=True)
class ModemConfig:
    """Configuration for acoustic FSK framing, modulation, and channel guards."""

    mark_freq_hz: float = 1800.0
    space_freq_hz: float = 1200.0
    symbol_duration_s: float = 0.01
    speed_of_sound_mps: float = DEFAULT_SPEED_OF_SOUND_MPS
    preamble_bytes: bytes = DEFAULT_PREAMBLE
    sync_word: int = DEFAULT_SYNC_WORD
    max_doppler_hz: float = 50.0
    min_symbol_duration_s: float = 0.002
    max_relative_speed_mps: float = 15.0


@dataclass(frozen=True)
class AcousticFrame:
    """Decoded or framed acoustic packet with sequence, payload, and CRC-16."""

    seq: int
    payload: bytes
    crc16: int
    wire_bytes: bytes


@dataclass(frozen=True)
class EncodedPacket:
    """FSK-modulated bit and tone sequence produced from an acoustic frame."""

    frame: AcousticFrame
    bits: tuple[int, ...]
    frequencies_hz: tuple[float, ...]
    duration_s: float


def validate_modem_config(cfg: ModemConfig) -> None:
    """Validate FSK frequencies, framing headers, and baseline timing guards."""
    floats = (
        cfg.mark_freq_hz, cfg.space_freq_hz, cfg.symbol_duration_s,
        cfg.speed_of_sound_mps, cfg.max_doppler_hz, cfg.min_symbol_duration_s,
        cfg.max_relative_speed_mps,
    )
    if not all(math.isfinite(v) for v in floats):
        raise AcousticModemError("modem config floating-point values must be finite")
    if cfg.mark_freq_hz <= 0.0 or cfg.space_freq_hz <= 0.0 or cfg.speed_of_sound_mps <= 0.0:
        raise AcousticModemError("frequencies and speed_of_sound_mps must be positive")
    if cfg.mark_freq_hz == cfg.space_freq_hz:
        raise AcousticModemError("mark_freq_hz and space_freq_hz must differ")
    if cfg.symbol_duration_s <= 0.0 or cfg.min_symbol_duration_s <= 0.0:
        raise SymbolDurationGuardError("symbol durations must be positive")
    if cfg.max_doppler_hz < 0.0 or cfg.max_relative_speed_mps < 0.0:
        raise DopplerGuardError("Doppler and relative speed limits must be non-negative")
    if not cfg.preamble_bytes or not (0 <= cfg.sync_word <= 0xFFFF):
        raise AcousticModemError("preamble_bytes must be non-empty and sync_word must fit uint16")
    if cfg.symbol_duration_s < cfg.min_symbol_duration_s:
        raise SymbolDurationGuardError("symbol_duration_s is below min_symbol_duration_s")
    if abs(cfg.mark_freq_hz - cfg.space_freq_hz) * cfg.symbol_duration_s < 1.0 - 1e-9:
        raise SymbolDurationGuardError("tone spacing * symbol_duration_s must be >= 1.0")
