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
