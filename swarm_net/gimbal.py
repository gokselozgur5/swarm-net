"""3-axis camera gimbal target lock and stabilization."""

from dataclasses import dataclass
import math


def wrap_angle(angle_rad: float) -> float:
    """Wrap angle in radians to [-pi, pi]."""
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi


def clamp(value: float, low: float, high: float) -> float:
    """Clamp value to [low, high]."""
    return max(low, min(high, value))


@dataclass(frozen=True)
class GimbalConfig:
    """Configuration limits and gains for a 3-axis gimbal."""

    max_roll_rad: float = math.radians(35.0)
    max_pitch_rad: float = math.radians(85.0)
    max_yaw_rate_rad_s: float = math.radians(120.0)
    max_tilt_rate_rad_s: float = math.radians(90.0)
    kp_stabilize: float = 4.0
    kp_track: float = 3.5


@dataclass
class GimbalState:
    """Current 3-axis gimbal orientation in radians."""

    roll_rad: float = 0.0
    pitch_rad: float = 0.0
    yaw_rad: float = 0.0
