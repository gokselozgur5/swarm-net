"""3D helical loiter-climb and loiter-descent trajectory planner."""

from dataclasses import dataclass
import math
import sys


@dataclass(frozen=True)
class HelixClimbConfig:
    """Configuration for 3D helical loiter-climb or loiter-descent planning."""

    radius_m: float
    airspeed_mps: float
    max_climb_angle_rad: float

    def validate(self) -> None:
        """Validate finite, positive physical bounds for config parameters."""
        if not math.isfinite(self.radius_m) or self.radius_m <= 0.0:
            raise ValueError("radius_m must be finite and positive")
        if not math.isfinite(self.airspeed_mps) or self.airspeed_mps <= 0.0:
            raise ValueError("airspeed_mps must be finite and positive")
        if (
            not math.isfinite(self.max_climb_angle_rad)
            or self.max_climb_angle_rad <= 0.0
            or self.max_climb_angle_rad >= math.pi / 2.0
        ):
            raise ValueError("max_climb_angle_rad must be in (0, pi/2)")


@dataclass(frozen=True)
class HelixWaypoint:
    """Sampled 3D waypoint along a helical loiter trajectory."""

    x_m: float
    y_m: float
    z_m: float
    heading_rad: float


@dataclass(frozen=True)
class HelixClimbPlan:
    """Computed 3D helical trajectory summary."""

    full_turns: int
    turn_radius_m: float
    climb_angle_rad: float
    vertical_pitch_m: float
    arc_length_m: float


def plan_helix_climb(
    config: HelixClimbConfig,
    start_z_m: float,
    target_z_m: float,
) -> HelixClimbPlan:
    """Plan a 3D helical loiter-climb or loiter-descent from start_z_m to target_z_m."""
    config.validate()
    if not math.isfinite(start_z_m) or not math.isfinite(target_z_m):
        raise ValueError("start_z_m and target_z_m must be finite")
    delta_z = target_z_m - start_z_m
    if abs(delta_z) <= sys.float_info.epsilon:
        return HelixClimbPlan(0, config.radius_m, 0.0, 0.0, 0.0)
    circumference = math.tau * config.radius_m
    max_dz_per_turn = circumference * math.tan(config.max_climb_angle_rad)
    ratio = abs(delta_z) / max_dz_per_turn
    whole = math.floor(ratio)
    if whole < ratio <= whole + 1e-9:
        ratio = whole
    full_turns = max(1, math.ceil(ratio))
    vertical_pitch_m = delta_z / full_turns
    climb_angle_rad = math.atan(vertical_pitch_m / circumference)
    arc_length_m = math.hypot(circumference * full_turns, delta_z)
    return HelixClimbPlan(
        full_turns=full_turns,
        turn_radius_m=config.radius_m,
        climb_angle_rad=climb_angle_rad,
        vertical_pitch_m=vertical_pitch_m,
        arc_length_m=arc_length_m,
    )


def sample_helix_waypoints(
    plan: HelixClimbPlan,
    center_x_m: float,
    center_y_m: float,
    start_z_m: float,
    steps: int,
) -> list[HelixWaypoint]:
    """Sample 3D waypoints along a planned helix."""
    if steps < 2:
        raise ValueError("steps must be at least 2")
    if not all(math.isfinite(v) for v in (center_x_m, center_y_m, start_z_m)):
        raise ValueError("center coordinates and start_z_m must be finite")
    total_theta = math.tau * plan.full_turns
    total_dz = plan.vertical_pitch_m * plan.full_turns
    waypoints: list[HelixWaypoint] = []
    for i in range(steps):
        t = i / (steps - 1)
        theta = total_theta * t
        waypoints.append(
            HelixWaypoint(
                x_m=center_x_m + plan.turn_radius_m * math.cos(theta),
                y_m=center_y_m + plan.turn_radius_m * math.sin(theta),
                z_m=start_z_m + total_dz * t,
                heading_rad=(theta + math.pi / 2.0) % math.tau,
            )
        )
    return waypoints
