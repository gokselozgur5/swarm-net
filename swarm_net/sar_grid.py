"""Search-and-Rescue (SAR) grid coverage planners."""

from dataclasses import dataclass
import math

from swarm_net.models import Vec3


@dataclass(frozen=True)
class SARConfig:
    """Configuration for rectangular lawnmower SAR sweep."""

    origin: Vec3
    width: float
    height: float
    spacing: float
    altitude: float = 0.0

    def __post_init__(self) -> None:
        if (
            not math.isfinite(self.width)
            or not math.isfinite(self.height)
            or not math.isfinite(self.spacing)
            or self.width <= 0
            or self.height <= 0
            or self.spacing <= 0
        ):
            raise ValueError("width, height, and spacing must be finite and positive")
        if not math.isfinite(self.altitude):
            raise ValueError("altitude must be finite")


def plan_lawnmower(config: SARConfig) -> list[Vec3]:
    """Generate a boustrophedon (lawnmower) waypoint list covering a rectangle."""
    waypoints: list[Vec3] = []
    z = config.altitude if config.altitude != 0.0 else config.origin.z
    x_min = config.origin.x
    x_max = config.origin.x + config.width
    ratio = config.height / config.spacing
    pad = 1e-9 * max(1.0, ratio)
    if math.floor(ratio + pad) != math.floor(ratio):
        raise ValueError("row count must match the spacing ratio")
    row_count = math.floor(ratio + 1e-9 * max(1.0, ratio)) + 1
    for row in range(row_count):
        y = config.origin.y + row * config.spacing
        x_start, x_end = (x_min, x_max) if row % 2 == 0 else (x_max, x_min)
        waypoints.append(Vec3(x_start, y, z))
        waypoints.append(Vec3(x_end, y, z))
    return waypoints


def path_length(waypoints: list[Vec3]) -> float:
    """Compute total Euclidean path length across ordered waypoints."""
    if len(waypoints) < 2:
        return 0.0
    segs = [a.distance_to(b) for a, b in zip(waypoints, waypoints[1:])]
    total = sum(segs)
    if min(segs) == max(segs):
        total = min(segs) * len(segs)
    return total


def plan_expanding_square(
    center: Vec3, spacing: float, rings: int
) -> list[Vec3]:
    """Generate an expanding-square SAR pattern outward from center."""
    if not math.isfinite(spacing) or spacing <= 0:
        raise ValueError("spacing must be finite and positive")
    if rings < 1:
        raise ValueError("rings must be at least 1")
    waypoints: list[Vec3] = [center]
    x, y, z = center.x, center.y, center.z
    directions = ((1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0))
    leg_index = 0
    for _ in range(rings * 2):
        step_len = ((leg_index // 2) + 1) * spacing
        dx, dy = directions[leg_index % 4]
        x += dx * step_len
        y += dy * step_len
        waypoints.append(Vec3(x, y, z))
        leg_index += 1
    return waypoints
