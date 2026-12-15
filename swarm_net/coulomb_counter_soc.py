"""Trapezoidal Coulomb counter SoC estimator with OCV rest recalibration."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class CoulombCounterConfig:
    capacity_ah: float = 10.0
    peukert_exp: float = 1.05
    coulombic_eff: float = 0.98
    rest_current_a: float = 0.1
    ocv_blend_alpha: float = 0.15


class CoulombCounter:
    def __init__(self, config: CoulombCounterConfig, initial_soc: float = 1.0) -> None:
        if not math.isfinite(config.capacity_ah) or config.capacity_ah <= 0.0:
            raise ValueError("capacity_ah must be finite and positive")
        if not math.isfinite(config.peukert_exp) or config.peukert_exp < 1.0:
            raise ValueError("peukert_exp must be finite and >= 1.0")
        if not math.isfinite(config.coulombic_eff) or not (0.0 < config.coulombic_eff <= 1.0):
            raise ValueError("coulombic_eff must be in (0, 1]")
        if not math.isfinite(initial_soc):
            raise ValueError("initial_soc must be finite")
        if initial_soc > 1.0:
            raise ValueError("initial_soc must be at most 1")
        if initial_soc < 0.0:
            raise ValueError("initial_soc must be non-negative")
        self.config = config
        self.soc = max(0.0, min(1.0, initial_soc))
        self._prev_current_a: float | None = None

    def step(self, current_a: float, dt_s: float, ocv_soc: float | None = None) -> float:
        if not math.isfinite(current_a) or not math.isfinite(dt_s) or dt_s <= 0.0:
            raise ValueError("current_a must be finite and dt_s must be finite and positive")
        avg_i = current_a if self._prev_current_a is None else 0.5 * (self._prev_current_a + current_a)
        self._prev_current_a = current_a
        eff_i = avg_i ** self.config.peukert_exp if avg_i >= 0.0 else avg_i * self.config.coulombic_eff
        delta_ah = eff_i * dt_s / 3600.0
        self.soc = max(0.0, min(1.0, self.soc - delta_ah / self.config.capacity_ah))
        if not math.isfinite(self.config.rest_current_a):
            raise ValueError("rest_current_a must be finite")
        if self.config.rest_current_a < 0.0:
            raise ValueError("rest_current_a must be non-negative")
        if abs(current_a) <= self.config.rest_current_a and ocv_soc is not None:
            if not math.isfinite(ocv_soc):
                raise ValueError("ocv_soc must be finite")
            if ocv_soc > 1.0:
                raise ValueError("ocv_soc must be at most 1")
            if ocv_soc < 0.0:
                raise ValueError("ocv_soc must be non-negative")
            if not math.isfinite(self.config.ocv_blend_alpha):
                raise ValueError("ocv_blend_alpha must be finite")
            if self.config.ocv_blend_alpha < 0.0:
                raise ValueError("ocv_blend_alpha must be non-negative")
            if self.config.ocv_blend_alpha > 1.0:
                raise ValueError("ocv_blend_alpha must be at most 1")
            alpha = max(0.0, min(1.0, self.config.ocv_blend_alpha))
            target = max(0.0, min(1.0, ocv_soc))
            if self.soc == target:
                self.soc = target
            else:
                self.soc = max(0.0, min(1.0, (1.0 - alpha) * self.soc + alpha * target))
        return self.soc
