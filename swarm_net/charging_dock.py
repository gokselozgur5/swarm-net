"""Autonomous charging pad queue and precision landing controller."""

from __future__ import annotations

import math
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
        if (
            not math.isfinite(self.dx_m)
            or not math.isfinite(self.dy_m)
            or not math.isfinite(self.dyaw_deg)
        ):
            raise ValueError("landing pose must be finite")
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


class ChargingDockQueue:
    """Manages charging pad reservations, priority queue, and precision landing."""

    def __init__(self, pad_ids: list[str], max_pos_m: float = 0.08, max_yaw_deg: float = 5.0) -> None:
        if not pad_ids:
            raise ValueError("pad_ids must not be empty")
        if not math.isfinite(max_pos_m) or max_pos_m < 0.0:
            raise ValueError("max_pos_m must be finite and non-negative")
        if not math.isfinite(max_yaw_deg) or max_yaw_deg < 0.0:
            raise ValueError("max_yaw_deg must be finite and non-negative")
        self.pads: dict[str, ChargingPad] = {pid: ChargingPad(pad_id=pid) for pid in pad_ids}
        self._queue: list[ChargeRequest] = []
        self._max_pos_m = max_pos_m
        self._max_yaw_deg = max_yaw_deg

    def enqueue(self, drone_id: str, battery_pct: float, requested_at: float) -> None:
        """Queue or refresh a waiting request; a current pad owner already has service."""
        if not 0.0 <= battery_pct <= 100.0:
            raise ValueError("battery_pct must be between 0 and 100")
        if any(pad.assigned_drone == drone_id for pad in self.pads.values()):
            return
        self._queue = [req for req in self._queue if req.drone_id != drone_id]
        self._queue.append(ChargeRequest(drone_id=drone_id, battery_pct=battery_pct, requested_at=requested_at))
        self._queue.sort(key=lambda r: (r.battery_pct, r.requested_at))

    def assign_next(self) -> tuple[str, str] | None:
        """Assign the highest-priority queued drone to an idle pad."""
        if not self._queue:
            return None
        for pad in self.pads.values():
            if pad.state == PadState.IDLE:
                req = self._queue.pop(0)
                pad.state = PadState.RESERVED
                pad.assigned_drone = req.drone_id
                return pad.pad_id, req.drone_id
        return None

    def attempt_landing(self, pad_id: str, drone_id: str, pose: LandingPose) -> bool:
        """Transition reserved pad to charging if pose is within landing tolerance."""
        pad = self.pads[pad_id]
        if pad.assigned_drone != drone_id or pad.state not in (PadState.RESERVED, PadState.LANDING):
            raise ValueError(f"pad {pad_id} is not reserved for {drone_id}")
        if pose.within_tolerance(self._max_pos_m, self._max_yaw_deg):
            pad.state = PadState.CHARGING
            return True
        pad.state = PadState.LANDING
        return False

    def release_pad(self, pad_id: str) -> None:
        """Clear pad assignment and mark it idle."""
        pad = self.pads[pad_id]
        pad.state = PadState.IDLE
        pad.assigned_drone = None
