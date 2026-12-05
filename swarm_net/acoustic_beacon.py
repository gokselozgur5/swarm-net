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


def speed_of_sound_at_temp(temp_c: float = 20.0) -> float:
    """Return speed of sound in dry air (m/s) for a given temperature in Celsius."""
    if not math.isfinite(temp_c) or temp_c <= -273.15:
        raise ValueError("temp_c must be finite and above absolute zero")
    return 331.3 * math.sqrt(1.0 + temp_c / 273.15)


def validate_beacon_config(cfg: BeaconConfig) -> None:
    """Validate solver parameters, speed of sound, and confidence scaling."""
    vals = (cfg.speed_of_sound_mps, cfg.min_snr_db, cfg.tolerance_m, cfg.damping, cfg.residual_scale_m)
    if not all(math.isfinite(v) for v in vals):
        raise ValueError("beacon config floating-point values must be finite")
    if cfg.speed_of_sound_mps <= 0.0 or cfg.tolerance_m <= 0.0 or cfg.residual_scale_m <= 0.0:
        raise ValueError("speed_of_sound_mps, tolerance_m, and residual_scale_m must be positive")
    if cfg.damping < 0.0 or cfg.max_iterations < 1:
        raise ValueError("damping must be non-negative and max_iterations >= 1")


def _is_valid_obs(obs: AcousticObservation) -> bool:
    p = obs.position
    nums = (p.x, p.y, p.z, obs.arrival_time_s, obs.snr_db, obs.weight)
    return all(math.isfinite(v) for v in nums) and obs.weight > 0.0


def filter_valid_observations(
    observations: Sequence[AcousticObservation],
    min_snr_db: float = 3.0,
) -> list[AcousticObservation]:
    """Filter finite, positive-weight observations meeting the minimum SNR threshold."""
    if not math.isfinite(min_snr_db):
        raise ValueError("min_snr_db must be finite")
    valid: list[AcousticObservation] = []
    for obs in observations:
        if not _is_valid_obs(obs):
            raise ValueError(f"observation from {obs.node_id!r} has non-finite or non-positive weight")
        if obs.snr_db >= min_snr_db:
            valid.append(obs)
    return valid
