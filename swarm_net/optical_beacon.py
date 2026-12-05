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


@dataclass(frozen=True)
class StrobeConfig:
    """Configuration for optical strobe framing, threshold, and parity."""

    bit_period_s: float = 0.02
    preamble_bits: tuple[int, ...] = (1, 0, 1, 0)
    id_bits: int = 8
    parity_bit: bool = True
    threshold: Optional[float] = None
    min_contrast: float = 1.5


@dataclass(frozen=True)
class TriangulationConfig:
    """Configuration for 2D/3D optical bearing triangulation and gating."""

    max_range_m: float = 10000.0
    min_baseline_m: float = 0.5
    min_cross_sin: float = 0.05
    regularization: float = 1e-6
    residual_scale_rad: float = 0.05


@dataclass(frozen=True)
class OpticalLocalization:
    """Triangulated 2D/3D optical beacon position and quality metrics."""

    beacon_id: Optional[int]
    position: Vec3
    is_3d: bool
    angular_rms_rad: float
    baseline_m: float
    gdop_proxy: float
    confidence: float
    used_observations: int
