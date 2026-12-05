"""Hex and quadrotor loss control allocation and degraded hover decision."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math


class AirframeKind(str, Enum):
    """Supported multirotor airframe geometries."""

    QUAD_X = "quad_x"
    QUAD_PLUS = "quad_plus"
    HEX_X = "hex_x"
    HEX_PLUS = "hex_plus"


class FlightControlMode(str, Enum):
    """Flight control operating mode under rotor health status."""

    NOMINAL_HOVER = "nominal_hover"
    DEGRADED_HOVER = "degraded_hover"
    CONTROLLED_SPIN_DESCENT = "controlled_spin_descent"
    EMERGENCY_CUTOFF = "emergency_cutoff"


@dataclass(frozen=True)
class RotorSpec:
    """Physical placement and thrust bounds of a single rotor."""

    rotor_id: int
    x_m: float
    y_m: float
    spin_dir: int
    max_thrust_n: float
    min_thrust_n: float = 0.0


@dataclass(frozen=True)
class WrenchCommand:
    """Desired total thrust and body-axis moments."""

    thrust_n: float
    roll_nm: float = 0.0
    pitch_nm: float = 0.0
    yaw_nm: float = 0.0
