"""Precision approach and flare glideslope controller for UAV landing."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math

from swarm_net.models import Vec3


class ApproachPhase(str, Enum):
    """Operational phase of precision approach and landing."""

    APPROACH = "approach"
    FLARE = "flare"
    TOUCHDOWN = "touchdown"
    GO_AROUND = "go_around"


@dataclass(frozen=True)
class GlideslopeConfig:
    """Configuration for 3D glideslope tracking, flare, and go-around safety."""

    glideslope_deg: float = 6.0
    approach_speed_mps: float = 10.0
    flare_altitude_m: float = 3.0
    flare_tau_s: float = 1.2
    touchdown_sink_mps: float = 0.4
    max_descent_rate_mps: float = 4.0
    max_climb_rate_mps: float = 3.5
    go_around_climb_mps: float = 2.5
    kp_vertical: float = 0.8
    kp_lateral: float = 0.6
    max_vertical_error_m: float = 5.0
    max_lateral_error_m: float = 4.0
    max_sink_rate_mps: float = 5.0
    touchdown_altitude_m: float = 0.15

