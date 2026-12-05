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
