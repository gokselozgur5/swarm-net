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
    if not math.isfinite(uav_speed) or uav_speed <= 0.0 or not math.isfinite(max_time_s) or max_time_s <= 0.0:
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
        if 0.0 < abs(b) < 1e-9:
            raise ValueError("along-track rate must reach 1e-9")
        if abs(b) < 1e-9:
            if 0.0 < c <= 1e-9:
                raise ValueError("separation squared must exceed 1e-9")
            return 0.0 if c <= 1e-9 else None
        t = -c / b
        return t if t >= 0.0 else None
    disc = b * b - 4.0 * a * c
    if disc < 0.0:
        return None
    sqrt_d = math.sqrt(disc)
    roots = [r for r in ((-b - sqrt_d) / (2.0 * a), (-b + sqrt_d) / (2.0 * a)) if r >= 0.0]
    return min(roots) if roots else None


class CarrierSyncController:
    """State machine synchronizing UAV approach and landing onto a moving UGV."""

    def __init__(
        self, align_radius_m: float = 2.0, dock_alt_m: float = 0.25, min_battery_pct: float = 12.0
    ) -> None:
        self.align_radius_m = align_radius_m
        self.dock_alt_m = dock_alt_m
        self.min_battery_pct = min_battery_pct
        self.state = RendezvousState.IDLE

    def step(
        self, uav: CarrierPose, ugv: CarrierPose, uav_speed: float, battery_pct: float
    ) -> tuple[RendezvousState, tuple[float, float, float]]:
        """Advance sync state and return (state, (vx_cmd, vy_cmd, vz_cmd))."""
        if not math.isfinite(battery_pct) or (
            battery_pct < self.min_battery_pct and self.state != RendezvousState.DOCKED
        ):
            self.state = RendezvousState.ABORTED
            return self.state, (0.0, 0.0, 0.0)
        if not math.isfinite(uav_speed) or uav_speed <= 0.0:
            self.state = RendezvousState.ABORTED
            return self.state, (0.0, 0.0, 0.0)
        dx, dy, dz = ugv.x - uav.x, ugv.y - uav.y, ugv.z - uav.z
        horiz_dist = math.hypot(dx, dy)
        if horiz_dist <= self.align_radius_m and abs(dz) <= self.dock_alt_m:
            self.state = RendezvousState.DOCKED
            return self.state, (ugv.vx, ugv.vy, 0.0)
        if horiz_dist <= self.align_radius_m:
            self.state = RendezvousState.ALIGN
            vz_cmd = max(-1.5, min(1.5, dz))
            return self.state, (ugv.vx + dx, ugv.vy + dy, vz_cmd)
        self.state = RendezvousState.APPROACH
        plan = predict_rendezvous(uav, ugv, uav_speed)
        tx, ty = (plan.x - uav.x, plan.y - uav.y) if plan.reachable else (dx, dy)
        norm = math.hypot(tx, ty) or 1.0
        return self.state, (uav_speed * tx / norm, uav_speed * ty / norm, 0.0)
