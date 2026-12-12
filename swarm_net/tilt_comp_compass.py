"""Roll/pitch tilt-compensated 3-axis magnetometer heading estimator."""

from __future__ import annotations

import math
from dataclasses import dataclass

from swarm_net.angle_wrap_math import wrap_2pi


@dataclass(frozen=True)
class TiltCompConfig:
    """Configuration for TiltCompCompass."""

    declination_rad: float = 0.0
    min_horiz_norm: float = 1e-6


@dataclass(frozen=True)
class CompassHeading:
    """Output of a tilt-compensated compass reading."""

    heading_rad: float
    horiz_norm: float


class TiltCompCompass:
    """Roll/pitch tilt-compensated 3-axis magnetometer heading estimator."""

    def __init__(self, config: TiltCompConfig | None = None) -> None:
        self.config = config or TiltCompConfig()

    def estimate(
        self,
        mag: tuple[float, float, float],
        roll_rad: float,
        pitch_rad: float,
    ) -> CompassHeading:
        """Estimate true heading (rad in [0, 2*pi)) from body-frame mag and roll/pitch."""
        if not all(
            math.isfinite(v)
            for v in (*mag, roll_rad, pitch_rad, self.config.declination_rad)
        ):
            raise ValueError("Non-finite input to TiltCompCompass.estimate")
        sr, cr = math.sin(roll_rad), math.cos(roll_rad)
        sp, cp = math.sin(pitch_rad), math.cos(pitch_rad)
        xh = mag[0] * cp + mag[1] * sr * sp + mag[2] * cr * sp
        yh = mag[1] * cr - mag[2] * sr
        horiz_norm = math.hypot(xh, yh)
        if not math.isfinite(self.config.min_horiz_norm):
            raise ValueError("min_horiz_norm must be finite")
        if horiz_norm < self.config.min_horiz_norm:
            raise ValueError("Weak horizontal magnetic field")
        heading_rad = wrap_2pi(math.atan2(-yh, xh) + self.config.declination_rad)
        return CompassHeading(heading_rad=heading_rad, horiz_norm=horiz_norm)
