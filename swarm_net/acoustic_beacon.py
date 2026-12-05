"""TDOA acoustic emergency beacon localizer for 2D and 3D swarm arrays."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Sequence

from .models import Vec3

DEFAULT_SPEED_OF_SOUND_MPS = 343.0


@dataclass(frozen=True)
class AcousticObservation:
    """Single acoustic arrival observation from a swarm receiver node."""

    node_id: str
    position: Vec3
    arrival_time_s: float
    snr_db: float = 20.0
    weight: float = 1.0


@dataclass(frozen=True)
class BeaconConfig:
    """Configuration for TDOA acoustic beacon localization and confidence."""

    speed_of_sound_mps: float = DEFAULT_SPEED_OF_SOUND_MPS
    min_snr_db: float = 3.0
    max_iterations: int = 50
    tolerance_m: float = 1e-5
    damping: float = 1e-4
    residual_scale_m: float = 1.0


@dataclass(frozen=True)
class BeaconEstimate:
    """Estimated beacon position, solver convergence status, and confidence."""

    position: Vec3
    is_3d: bool
    residual_rms_m: float
    confidence: float
    iterations: int
    converged: bool
    used_observations: int
