"""Autonomous charging pad queue and precision landing controller."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum


class PadState(str, Enum):
    """Operational state of an autonomous charging pad."""

    IDLE = "idle"
    RESERVED = "reserved"
    LANDING = "landing"
    CHARGING = "charging"
    FAULT = "fault"


@dataclass(frozen=True)
class LandingPose:
    """2D+yaw alignment error relative to pad fiducial center."""

    dx_m: float
    dy_m: float
    dyaw_deg: float

    def within_tolerance(self, max_pos_m: float = 0.08, max_yaw_deg: float = 5.0) -> bool:
        """Return True if lateral and heading errors are within landing limits."""
        return (self.dx_m ** 2 + self.dy_m ** 2) ** 0.5 <= max_pos_m and abs(self.dyaw_deg) <= max_yaw_deg


@dataclass
class ChargingPad:
    """Physical charging pad slot managed by the dock controller."""

    pad_id: str
    state: PadState = PadState.IDLE
    assigned_drone: str | None = None


@dataclass(frozen=True)
class ChargeRequest:
    """Queued charging request ordered by battery urgency and timestamp."""

    drone_id: str
    battery_pct: float
    requested_at: float
