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
