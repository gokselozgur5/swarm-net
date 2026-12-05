"""Cold-weather LiPo pre-heat and thermal floor guard."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from enum import Enum
import math


class HeaterControlMode(str, Enum):
    """Battery heater duty control strategy."""

    PID = "pid"
    BANG_BANG = "bang_bang"


class ThermalPhase(str, Enum):
    """Operational battery heating and cold-protection phase."""

    IDLE = "idle"
    PREFLIGHT_WARMUP = "preflight_warmup"
    READY = "ready"
    IN_FLIGHT_FLOOR = "in_flight_floor"
    CRITICAL_COLD = "critical_cold"
    CUTOUT = "cutout"


@dataclass(frozen=True)
class BatteryHeaterConfig:
    """Configuration for LiPo cold-weather heating and low-temperature derating."""

    preflight_target_c: float = 18.0
    preflight_min_temp_c: float = 12.0
    inflight_floor_c: float = 10.0
    derate_below_temp_c: float = 10.0
    severe_cold_temp_c: float = -5.0
    cutout_max_temp_c: float = 35.0
    hysteresis_c: float = 1.5
    kp: float = 0.12
    ki: float = 0.02
    kd: float = 0.05
    integral_limit: float = 10.0
    max_duty: float = 1.0
    max_heater_power_w: float = 45.0
    min_derate_factor: float = 0.25
    nominal_max_discharge_c: float = 25.0
    min_cell_voltage_v: float = 3.55
    max_cell_spread_v: float = 0.12
    min_preflight_soc_pct: float = 30.0
    min_heater_soc_pct: float = 15.0
    heat_capacity_j_per_k: float = 850.0
    thermal_resistance_k_per_w: float = 2.0
    default_mode: HeaterControlMode = HeaterControlMode.PID
