"""Expanding constant-spacing Archimedean spiral SAR waypoint generator."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class SpiralConfig:
    """Configuration for an expanding Archimedean spiral search pattern."""

    center_x: float
    center_y: float
    lane_spacing_m: float
    max_radius_m: float
    arc_step_m: float
    initial_angle_rad: float = 0.0

    def validate(self) -> None:
        """Validate all configuration parameters."""
        vals = (
            self.center_x,
            self.center_y,
            self.lane_spacing_m,
            self.max_radius_m,
            self.arc_step_m,
            self.initial_angle_rad,
        )
        if any(not math.isfinite(v) for v in vals):
            raise ValueError("All spiral parameters must be finite.")
        if self.lane_spacing_m <= 0.0:
            raise ValueError("lane_spacing_m must be positive.")
        if self.max_radius_m <= 0.0:
            raise ValueError("max_radius_m must be positive.")
        if self.arc_step_m <= 0.0:
            raise ValueError("arc_step_m must be positive.")


@dataclass(frozen=True)
class SpiralWaypoint:
    """A single generated search-and-rescue waypoint."""

    x: float
    y: float
    radius_m: float
    angle_rad: float


def generate_spiral_waypoints(config: SpiralConfig) -> list[SpiralWaypoint]:
    """Generate expanding Archimedean spiral waypoints with constant arc-step sampling."""
    config.validate()
    b = config.lane_spacing_m / math.tau
    theta = 0.0
    waypoints: list[SpiralWaypoint] = []
    while True:
        r = b * theta
        if r > config.max_radius_m:
            break
        angle = config.initial_angle_rad + theta
        waypoints.append(
            SpiralWaypoint(
                x=config.center_x + r * math.cos(angle),
                y=config.center_y + r * math.sin(angle),
                radius_m=r,
                angle_rad=angle,
            )
        )
        theta += config.arc_step_m / math.hypot(r, b)
    return waypoints


def total_path_length(waypoints: list[SpiralWaypoint]) -> float:
    """Compute total Euclidean path length across a sequence of waypoints."""
    segs = [
        math.hypot(b.x - a.x, b.y - a.y)
        for a, b in zip(waypoints, waypoints[1:])
    ]
    if not segs:
        return 0.0
    total = sum(segs)
    if min(segs) == max(segs):
        total = min(segs) * len(segs)
    return total
