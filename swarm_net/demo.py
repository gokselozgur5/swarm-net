"""One-command TUI demo runner with ASCII radar grid and live telemetry."""

from __future__ import annotations

import sys
import time
from typing import Dict, List, Optional, Set, TextIO

from swarm_net.models import DroneState, Task, Vec3
from swarm_net.sim import SwarmSimulation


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


def apply_demo_events(
    sim: SwarmSimulation,
    step_idx: int,
    jammed_ids: Set[str],
) -> List[str]:
    """Simulate jamming and failover events at scheduled demo steps."""
    events: List[str] = []
    ordered = sorted(sim.drones.keys())
    if step_idx == 3 and ordered:
        target = ordered[0]
        jammed_ids.add(target)
        sim.drones[target].alive = False
        events.append(f"JAMMING: {target} link lost; failover triggered")
    elif step_idx == 6 and jammed_ids:
        recovered = sorted(jammed_ids)[0]
        jammed_ids.remove(recovered)
        sim.drones[recovered].alive = True
        events.append(f"FAILOVER: {recovered} recovered and rejoined mesh")
    return events


def format_telemetry_summary(sim: SwarmSimulation, events: List[str]) -> str:
    """Format a compact live telemetry summary for the current simulation step."""
    total_drones = len(sim.drones)
    alive_drones = sum(1 for d in sim.drones.values() if d.alive)
    total_tasks = len(sim.tasks)
    done_tasks = sum(1 for t in sim.tasks.values() if t.completed)
    avg_bat = (
        sum(d.battery for d in sim.drones.values()) / total_drones
        if total_drones
        else 0.0
    )
    lines = [
        f"TIME: {sim.sim_time:5.1f}s | ALIVE: {alive_drones}/{total_drones} | "
        f"TASKS: {done_tasks}/{total_tasks} | AVG_BAT: {avg_bat:5.1f}%",
    ]
    for event in events[-3:]:
        lines.append(f"EVENT: {event}")
    return "\n".join(lines)


def build_default_sim() -> SwarmSimulation:
    """Create a default 3-drone, 3-task simulation for the TUI demo."""
    drones = {
        "uav-1": DroneState("uav-1", Vec3(10.0, 15.0, 10.0)),
        "uav-2": DroneState("uav-2", Vec3(50.0, 20.0, 10.0)),
        "uav-3": DroneState("uav-3", Vec3(80.0, 75.0, 10.0)),
    }
    tasks = {
        "t-1": Task("t-1", Vec3(85.0, 20.0, 10.0)),
        "t-2": Task("t-2", Vec3(20.0, 80.0, 10.0)),
        "t-3": Task("t-3", Vec3(50.0, 50.0, 10.0)),
    }
    return SwarmSimulation(drones=drones, tasks=tasks, speed_mps=12.0)


def run_demo(
    steps: int = 12,
    delay: float = 0.0,
    stream: Optional[TextIO] = None,
) -> int:
    """Run the one-command ASCII radar and telemetry demo."""
    out = stream or sys.stdout
    sim = build_default_sim()
    jammed: Set[str] = set()
    event_log: List[str] = []
    for idx in range(1, steps + 1):
        event_log.extend(apply_demo_events(sim, idx, jammed))
        sim.step(dt=1.0)
        frame = render_radar_grid(sim.drones)
        summary = format_telemetry_summary(sim, event_log)
        out.write(f"=== STEP {idx}/{steps} ===\n{frame}\n{summary}\n\n")
        if delay > 0.0:
            time.sleep(delay)
    return 0


if __name__ == "__main__":
    raise SystemExit(run_demo())
