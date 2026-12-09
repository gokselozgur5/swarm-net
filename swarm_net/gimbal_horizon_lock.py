"""Two-axis roll/pitch camera gimbal horizon-lock stabilizer."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class GimbalLimits:
    """Mechanical travel limits for roll and pitch axes in degrees."""

    roll_min_deg: float
    roll_max_deg: float
    pitch_min_deg: float
    pitch_max_deg: float

    def __post_init__(self) -> None:
        vals = (self.roll_min_deg, self.roll_max_deg, self.pitch_min_deg, self.pitch_max_deg)
        if not all(math.isfinite(v) for v in vals):
            raise ValueError("Gimbal limits must be finite")
        if self.roll_min_deg > self.roll_max_deg or self.pitch_min_deg > self.pitch_max_deg:
            raise ValueError("Gimbal min limit cannot exceed max limit")


@dataclass(frozen=True)
class GimbalCommand:
    """Output gimbal command with per-axis saturation indicators."""

    roll_deg: float
    pitch_deg: float
    roll_saturated: bool
    pitch_saturated: bool


def _clamp_axis(value: float, min_val: float, max_val: float) -> tuple[float, bool]:
    if value < min_val:
        return min_val, True
    if value > max_val:
        return max_val, True
    return value, False


def compute_horizon_lock(
    vehicle_roll_deg: float,
    vehicle_pitch_deg: float,
    target_roll_deg: float,
    target_pitch_deg: float,
    limits: GimbalLimits,
) -> GimbalCommand:
    """Computes compensating gimbal angles with mechanical travel clamping."""
    if not all(math.isfinite(v) for v in (vehicle_roll_deg, vehicle_pitch_deg, target_roll_deg, target_pitch_deg)):
        raise ValueError("Attitude and target angles must be finite")
    roll_deg, roll_sat = _clamp_axis(target_roll_deg - vehicle_roll_deg, limits.roll_min_deg, limits.roll_max_deg)
    pitch_deg, pitch_sat = _clamp_axis(target_pitch_deg - vehicle_pitch_deg, limits.pitch_min_deg, limits.pitch_max_deg)
    return GimbalCommand(roll_deg=roll_deg, pitch_deg=pitch_deg, roll_saturated=roll_sat, pitch_saturated=pitch_sat)
