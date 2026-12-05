"""Feedforward wind gust rejection and attitude tilt compensation."""

from __future__ import annotations

from dataclasses import dataclass
import math

from swarm_net.models import Vec3


def _require_finite(value: float, name: str) -> None:
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")


def _require_finite_vec3(vec: Vec3, name: str) -> None:
    _require_finite(vec.x, f"{name}.x")
    _require_finite(vec.y, f"{name}.y")
    _require_finite(vec.z, f"{name}.z")


@dataclass(frozen=True)
class WindRejectorConfig:
    """Configuration parameters for disturbance observer and tilt compensation."""

    mass_kg: float = 1.5
    drag_coeff: float = 0.45
    observer_gain: float = 5.0
    air_lpf_tau_s: float = 0.15
    feedforward_gain: float = 1.0
    gust_onset_thresh_mps2: float = 1.2
    max_tilt_rad: float = math.radians(30.0)
    gravity_mps2: float = 9.80665

    def __post_init__(self) -> None:
        for attr in ("mass_kg", "observer_gain", "air_lpf_tau_s", "gust_onset_thresh_mps2", "gravity_mps2"):
            val = getattr(self, attr)
            _require_finite(val, attr)
            if val <= 0.0:
                raise ValueError(f"{attr} must be positive")
        _require_finite(self.drag_coeff, "drag_coeff")
        _require_finite(self.feedforward_gain, "feedforward_gain")
        if self.drag_coeff < 0.0 or self.feedforward_gain < 0.0:
            raise ValueError("drag_coeff and feedforward_gain must be non-negative")
        _require_finite(self.max_tilt_rad, "max_tilt_rad")
        if not (0.0 < self.max_tilt_rad < math.pi / 2.0):
            raise ValueError("max_tilt_rad must be in (0, pi/2)")
