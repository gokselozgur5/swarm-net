"""Quadratic aerodynamic drag, rotor thrust-to-weight, and climb power model."""

from __future__ import annotations

from dataclasses import dataclass
import math


GRAVITY = 9.80665
AIR_DENSITY_SEA_LEVEL = 1.225


@dataclass(frozen=True)
class AeroParams:
    """Physical parameters for a multirotor UAV."""

    mass_kg: float
    drag_coeff: float = 1.05
    frontal_area_m2: float = 0.08
    air_density: float = AIR_DENSITY_SEA_LEVEL
    rotor_efficiency: float = 0.72
    disk_area_m2: float = 0.12

    def __post_init__(self) -> None:
        fields = (
            self.mass_kg,
            self.drag_coeff,
            self.frontal_area_m2,
            self.air_density,
            self.rotor_efficiency,
            self.disk_area_m2,
        )
        if not all(math.isfinite(val) for val in fields):
            raise ValueError("AeroParams fields must be finite")
        if self.mass_kg <= 0 or self.disk_area_m2 <= 0 or self.rotor_efficiency <= 0:
            raise ValueError("mass_kg, disk_area_m2, and rotor_efficiency must be positive")
        if self.drag_coeff < 0 or self.frontal_area_m2 < 0 or self.air_density <= 0:
            raise ValueError("drag_coeff/frontal_area_m2 must be >= 0 and air_density > 0")


def quadratic_drag_force(speed_mps: float, params: AeroParams) -> float:
    """Compute quadratic aerodynamic drag force magnitude in Newtons."""
    if not math.isfinite(speed_mps):
        raise ValueError("speed_mps must be finite")
    return 0.5 * params.air_density * params.drag_coeff * params.frontal_area_m2 * (speed_mps ** 2)


def drag_vector_2d(vx: float, vy: float, params: AeroParams) -> tuple[float, float]:
    """Compute 2D opposing aerodynamic drag force (Fx, Fy) in Newtons."""
    speed = math.hypot(vx, vy)
    if speed == 0.0:
        return (0.0, 0.0)
    drag = quadratic_drag_force(speed, params)
    return (-drag * (vx / speed), -drag * (vy / speed))


def thrust_to_weight_ratio(total_thrust_n: float, params: AeroParams) -> float:
    """Compute dimensionless thrust-to-weight ratio (T/W)."""
    if not math.isfinite(total_thrust_n):
        raise ValueError("total_thrust_n must be finite")
    return total_thrust_n / (params.mass_kg * GRAVITY)


def climb_power_watts(climb_rate_mps: float, horizontal_speed_mps: float, params: AeroParams) -> float:
    """Estimate electrical rotor power in Watts for climb and forward drag."""
    if not (math.isfinite(climb_rate_mps) and math.isfinite(horizontal_speed_mps)):
        raise ValueError("climb_rate_mps and horizontal_speed_mps must be finite")
    weight_n = params.mass_kg * GRAVITY
    induced_vel = math.sqrt(weight_n / (2.0 * params.air_density * params.disk_area_m2))
    hover_power = weight_n * induced_vel
    climb_power = weight_n * climb_rate_mps
    parasitic_power = quadratic_drag_force(horizontal_speed_mps, params) * abs(horizontal_speed_mps)
    total_mech = max(0.0, hover_power + climb_power + parasitic_power)
    return total_mech / params.rotor_efficiency
