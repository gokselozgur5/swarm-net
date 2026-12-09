"""Brushless motor lumped-thermal estimator and thrust derating limiter."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class ThermalConfig:
    """Lumped-thermal and derating configuration for a brushless motor."""

    thermal_capacitance_j_per_k: float = 45.0
    thermal_resistance_k_per_w: float = 1.8
    copper_resistance_ohm: float = 0.08
    temp_coeff_per_k: float = 0.00393
    t_ref_c: float = 25.0
    t_derate_start_c: float = 90.0
    t_derate_full_c: float = 125.0
    min_derate_factor: float = 0.2

    def validate(self) -> None:
        """Validate configuration parameters for finiteness and physical bounds."""
        vals = (
            self.thermal_capacitance_j_per_k,
            self.thermal_resistance_k_per_w,
            self.copper_resistance_ohm,
            self.temp_coeff_per_k,
            self.t_ref_c,
            self.t_derate_start_c,
            self.t_derate_full_c,
            self.min_derate_factor,
        )
        if not all(math.isfinite(v) for v in vals):
            raise ValueError("non_finite_config_parameter")
        if self.thermal_capacitance_j_per_k <= 0.0 or self.thermal_resistance_k_per_w <= 0.0:
            raise ValueError("thermal_rc_must_be_positive")
        if self.copper_resistance_ohm < 0.0 or self.temp_coeff_per_k < 0.0:
            raise ValueError("resistance_must_be_non_negative")
        if self.t_derate_full_c <= self.t_derate_start_c:
            raise ValueError("invalid_derate_window")
        if not (0.0 <= self.min_derate_factor <= 1.0):
            raise ValueError("min_derate_factor_out_of_range")


class MotorThermalModel:
    """Lumped-thermal motor estimator and smooth thrust derating limiter."""

    def __init__(self, config: ThermalConfig | None = None, initial_temp_c: float = 25.0) -> None:
        self.config = config or ThermalConfig()
        self.config.validate()
        if not math.isfinite(initial_temp_c):
            raise ValueError("non_finite_initial_temp")
        self.temp_c = float(initial_temp_c)

    def derate_factor(self) -> float:
        """Compute smoothstep derating factor in [min_derate_factor, 1.0]."""
        t0, t1 = self.config.t_derate_start_c, self.config.t_derate_full_c
        if self.temp_c <= t0:
            return 1.0
        if self.temp_c >= t1:
            return self.config.min_derate_factor
        u = (self.temp_c - t0) / (t1 - t0)
        smooth = u * u * (3.0 - 2.0 * u)
        return 1.0 - smooth * (1.0 - self.config.min_derate_factor)

    def step(self, current_a: float, ambient_c: float, dt_s: float, thrust_cmd: float) -> float:
        """Advance thermal state by dt_s seconds and return limited thrust."""
        if not all(math.isfinite(v) for v in (current_a, ambient_c, dt_s, thrust_cmd)):
            raise ValueError("non_finite_step_input")
        if dt_s < 0.0:
            raise ValueError("dt_s_must_be_non_negative")
        r_eff = self.config.copper_resistance_ohm * max(
            0.0, 1.0 + self.config.temp_coeff_per_k * (self.temp_c - self.config.t_ref_c)
        )
        p_loss = current_a * current_a * r_eff
        p_cool = (self.temp_c - ambient_c) / self.config.thermal_resistance_k_per_w
        self.temp_c += ((p_loss - p_cool) / self.config.thermal_capacitance_j_per_k) * dt_s
        return thrust_cmd * self.derate_factor()
