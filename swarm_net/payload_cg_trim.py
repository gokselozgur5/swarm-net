"""Center-of-gravity shift and pitch/roll trim moment compensator."""

from dataclasses import dataclass
import math
from typing import Tuple


@dataclass(frozen=True)
class CgTrimConfig:
    gravity_mps2: float = 9.80665
    max_trim_moment_nm: float = 50.0


@dataclass(frozen=True)
class CgShiftResult:
    total_mass_kg: float
    cg_offset_xyz_m: Tuple[float, float, float]
    pitch_trim_nm: float
    roll_trim_nm: float
    saturated: bool


def _check_finite3(vec: Tuple[float, float, float]) -> None:
    if len(vec) != 3 or not all(math.isfinite(x) for x in vec):
        raise ValueError("vector must contain 3 finite numbers")


def compute_cg_trim(
    base_mass_kg: float,
    base_cg_m: Tuple[float, float, float],
    payload_mass_kg: float,
    payload_pos_m: Tuple[float, float, float],
    cfg: CgTrimConfig = CgTrimConfig(),
) -> CgShiftResult:
    """Compute CG shift and clamped pitch/roll trim moments."""
    if not (math.isfinite(cfg.gravity_mps2) and math.isfinite(cfg.max_trim_moment_nm)):
        raise ValueError("config values must be finite")
    if cfg.gravity_mps2 <= 0.0 or cfg.max_trim_moment_nm <= 0.0:
        raise ValueError("config values must be positive")
    if not (math.isfinite(base_mass_kg) and math.isfinite(payload_mass_kg)):
        raise ValueError("masses must be finite")
    if base_mass_kg <= 0.0 or payload_mass_kg < 0.0:
        raise ValueError("invalid mass")
    _check_finite3(base_cg_m)
    _check_finite3(payload_pos_m)

    total_mass = base_mass_kg + payload_mass_kg
    inv_mass = 1.0 / total_mass
    dx = payload_mass_kg * (payload_pos_m[0] - base_cg_m[0]) * inv_mass
    dy = payload_mass_kg * (payload_pos_m[1] - base_cg_m[1]) * inv_mass
    dz = payload_mass_kg * (payload_pos_m[2] - base_cg_m[2]) * inv_mass
    weight_n = total_mass * cfg.gravity_mps2
    raw_pitch = weight_n * dx
    raw_roll = weight_n * dy
    max_m = cfg.max_trim_moment_nm
    return CgShiftResult(
        total_mass_kg=total_mass,
        cg_offset_xyz_m=(dx, dy, dz),
        pitch_trim_nm=max(-max_m, min(max_m, raw_pitch)),
        roll_trim_nm=max(-max_m, min(max_m, raw_roll)),
        saturated=abs(raw_pitch) > max_m or abs(raw_roll) > max_m,
    )
