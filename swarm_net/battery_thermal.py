"""Battery thermal runaway and power derating model."""

from dataclasses import dataclass
from enum import Enum


class ThermalAlert(str, Enum):
    """Thermal safety alert levels."""

    NOMINAL = "nominal"
    DERATED = "derated"
    CRITICAL = "critical"
    RUNAWAY = "runaway"


@dataclass(frozen=True)
class ThermalThresholds:
    """Temperature thresholds in degrees Celsius."""

    derate_start_c: float = 45.0
    derate_end_c: float = 60.0
    critical_c: float = 65.0
    runaway_c: float = 80.0
    min_derate_factor: float = 0.2


@dataclass(frozen=True)
class ThermalState:
    """Instantaneous battery thermal state."""

    temp_c: float
    ambient_c: float = 25.0
    heat_capacity_j_per_k: float = 900.0
    thermal_resistance_k_per_w: float = 1.5
