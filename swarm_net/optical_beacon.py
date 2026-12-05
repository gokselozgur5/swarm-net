"""IR/visible optical strobe ID decoder and bearing triangulation localizer."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Sequence

from .models import Vec3

VALID_BANDS = ("ir", "visible")


@dataclass(frozen=True)
class StrobePulse:
    """Single optical intensity sample captured on an IR or visible sensor."""

    timestamp_s: float
    intensity: float
    band: str = "ir"


@dataclass(frozen=True)
class StrobeFrame:
    """Decoded optical strobe identifier frame with parity verification."""

    beacon_id: int
    band: str
    frame_start_s: float
    bit_period_s: float
    bit_count: int
    contrast_ratio: float
    parity_valid: bool


@dataclass(frozen=True)
class BearingObservation:
    """Line-of-sight azimuth/elevation ray from an observer drone."""

    observer_id: str
    observer_pos: Vec3
    azimuth_rad: float
    elevation_rad: float = 0.0
    confidence: float = 1.0
    beacon_id: Optional[int] = None
