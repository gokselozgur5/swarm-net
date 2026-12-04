"""One-command TUI demo runner with ASCII radar grid and live telemetry."""

from __future__ import annotations

from typing import Dict

from swarm_net.models import DroneState


def render_radar_grid(
    drones: Dict[str, DroneState],
    width: int = 32,
    height: int = 16,
    world_size: float = 100.0,
) -> str:
    """Render drone positions onto a bordered ASCII radar grid."""
    grid = [["." for _ in range(width)] for _ in range(height)]
    scale_x = (width - 1) / max(world_size, 1.0)
    scale_y = (height - 1) / max(world_size, 1.0)
    for drone in drones.values():
        gx = max(0, min(width - 1, int(round(drone.position.x * scale_x))))
        gy = max(0, min(height - 1, int(round(drone.position.y * scale_y))))
        marker = drone.drone_id[-1].upper() if drone.alive else "X"
        grid[height - 1 - gy][gx] = marker
    border = "+" + "-" * width + "+"
    rows = [border] + ["|" + "".join(row) + "|" for row in grid] + [border]
    return "\n".join(rows)
