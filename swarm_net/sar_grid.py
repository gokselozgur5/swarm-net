"""Search-and-Rescue (SAR) grid coverage planners."""

from dataclasses import dataclass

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
        if self.width <= 0 or self.height <= 0 or self.spacing <= 0:
            raise ValueError("width, height, and spacing must be positive")


def plan_lawnmower(config: SARConfig) -> list[Vec3]:
    """Generate a boustrophedon (lawnmower) waypoint list covering a rectangle."""
    waypoints: list[Vec3] = []
    z = config.altitude if config.altitude != 0.0 else config.origin.z
    y = config.origin.y
    y_max = config.origin.y + config.height
    x_min = config.origin.x
    x_max = config.origin.x + config.width
    row = 0
    while y <= y_max + 1e-9:
        x_start, x_end = (x_min, x_max) if row % 2 == 0 else (x_max, x_min)
        waypoints.append(Vec3(x_start, y, z))
        waypoints.append(Vec3(x_end, y, z))
        y += config.spacing
        row += 1
    return waypoints


def path_length(waypoints: list[Vec3]) -> float:
    """Compute total Euclidean path length across ordered waypoints."""
    if len(waypoints) < 2:
        return 0.0
    return sum(a.distance_to(b) for a, b in zip(waypoints, waypoints[1:]))
