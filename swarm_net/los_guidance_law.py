"""Fossen integral line-of-sight (ILOS) path-following guidance law."""

from __future__ import annotations

import math
from dataclasses import dataclass


def wrap_pi(angle_rad: float) -> float:
    """Wrap an angle in radians to [-pi, pi)."""
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi


@dataclass(frozen=True)
class LosGuidanceConfig:
    """Configuration for Fossen ILOS guidance."""

    lookahead_m: float
    kappa: float = 0.5
    max_integral_m: float = 10.0

    def __post_init__(self) -> None:
        for val in (self.lookahead_m, self.kappa, self.max_integral_m):
            if not math.isfinite(val):
                raise ValueError("ILOS configuration values must be finite")
        if self.lookahead_m <= 0.0:
            raise ValueError("lookahead_m must be positive")
        if self.kappa < 0.0:
            raise ValueError("kappa must be non-negative")
        if self.max_integral_m < 0.0:
            raise ValueError("max_integral_m must be non-negative")


class IlosGuidance:
    """Fossen integral line-of-sight guidance with anti-windup."""

    def __init__(self, config: LosGuidanceConfig) -> None:
        self.config = config
        self.y_int_m = 0.0

    def reset(self) -> None:
        self.y_int_m = 0.0

    def step(self, cross_track_m: float, path_angle_rad: float, dt_s: float) -> float:
        if not (math.isfinite(cross_track_m) and math.isfinite(path_angle_rad) and math.isfinite(dt_s)):
            raise ValueError("ILOS step inputs must be finite")
        if dt_s <= 0.0:
            raise ValueError("dt_s must be positive")
        delta = self.config.lookahead_m
        shifted = cross_track_m + self.config.kappa * self.y_int_m
        y_int_dot = (delta * cross_track_m) / (delta * delta + shifted * shifted)
        raw_int = self.y_int_m + y_int_dot * dt_s
        limit = self.config.max_integral_m
        self.y_int_m = max(-limit, min(limit, raw_int))
        los_angle = math.atan2(cross_track_m + self.config.kappa * self.y_int_m, delta)
        return wrap_pi(path_angle_rad - los_angle)
