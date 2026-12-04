"""UGV-UAV cooperative rendezvous and carrier sync."""

from dataclasses import dataclass
from enum import Enum
import math


class RendezvousState(Enum):
    """Lifecycle states for UAV-UGV carrier docking."""

    IDLE = "idle"
    APPROACH = "approach"
    ALIGN = "align"
    DOCKED = "docked"
    ABORTED = "aborted"


@dataclass(frozen=True)
class CarrierPose:
    """2D/3D kinematic state of a mobile UGV carrier or UAV."""

    x: float
    y: float
    z: float
    vx: float
    vy: float


@dataclass(frozen=True)
class RendezvousPlan:
    """Predicted intercept point and time-to-rendezvous."""

    x: float
    y: float
    time_s: float
    reachable: bool


def predict_rendezvous(
    uav: CarrierPose, ugv: CarrierPose, uav_speed: float, max_time_s: float = 120.0
) -> RendezvousPlan:
    """Predict intercept point for a UAV chasing a constant-velocity UGV."""
    if uav_speed <= 0.0:
        return RendezvousPlan(ugv.x, ugv.y, 0.0, False)
    dx, dy = ugv.x - uav.x, ugv.y - uav.y
    a = ugv.vx * ugv.vx + ugv.vy * ugv.vy - uav_speed * uav_speed
    b = 2.0 * (dx * ugv.vx + dy * ugv.vy)
    c = dx * dx + dy * dy
    t = _solve_intercept_time(a, b, c)
    if t is None or t > max_time_s:
        return RendezvousPlan(ugv.x, ugv.y, max_time_s, False)
    return RendezvousPlan(ugv.x + ugv.vx * t, ugv.y + ugv.vy * t, t, True)


def _solve_intercept_time(a: float, b: float, c: float) -> float | None:
    """Return smallest non-negative root of a*t^2 + b*t + c = 0."""
    if abs(a) < 1e-9:
        if abs(b) < 1e-9:
            return 0.0 if c <= 1e-9 else None
        t = -c / b
        return t if t >= 0.0 else None
    disc = b * b - 4.0 * a * c
    if disc < 0.0:
        return None
    sqrt_d = math.sqrt(disc)
    roots = [r for r in ((-b - sqrt_d) / (2.0 * a), (-b + sqrt_d) / (2.0 * a)) if r >= 0.0]
    return min(roots) if roots else None
