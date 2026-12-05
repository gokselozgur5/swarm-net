"""Multi-step virtual swarm simulation runner."""

from typing import Dict

from swarm_net.coordinator import SwarmCoordinator
from swarm_net.mesh import MeshNetwork
from swarm_net.models import DroneState, Task, Vec3


class SwarmSimulation:
    """Steps kinematics, mesh discovery, and decentralized coordination."""

    def __init__(
        self,
        drones: Dict[str, DroneState],
        tasks: Dict[str, Task],
        mesh: MeshNetwork | None = None,
        coordinator: SwarmCoordinator | None = None,
        speed_mps: float = 10.0,
    ) -> None:
        self.drones = drones
        self.tasks = tasks
        self.mesh = mesh or MeshNetwork()
        self.coordinator = coordinator or SwarmCoordinator()
        self.speed_mps = speed_mps
        self.sim_time = 0.0

    def step(self, dt: float = 1.0) -> None:
        """Advance simulation by dt seconds."""
        self.sim_time += dt
        self.mesh.discover_neighbors(self.drones)
        self.coordinator.reclaim_stale_tasks(self.drones, self.tasks, self.sim_time)
        self.coordinator.allocate_tasks(self.drones, self.tasks)
        for drone in self.drones.values():
            if drone.alive:
                drone.last_heartbeat = self.sim_time
        self._move_drones(dt)

    def _move_drones(self, dt: float) -> None:
        step_dist = self.speed_mps * dt
        for drone in self.drones.values():
            if not drone.alive or drone.active_task_id is None:
                continue
            task = self.tasks.get(drone.active_task_id)
            if task is None or task.completed:
                drone.active_task_id = None
                continue
            if task.assigned_to != drone.drone_id:
                continue
            dist = drone.position.distance_to(task.target)
            if dist <= step_dist:
                drone.position = task.target
                task.completed = True
                drone.active_task_id = None
            else:
                ratio = step_dist / dist
                drone.position = Vec3(
                    drone.position.x + (task.target.x - drone.position.x) * ratio,
                    drone.position.y + (task.target.y - drone.position.y) * ratio,
                    drone.position.z + (task.target.z - drone.position.z) * ratio,
                )
            drone.battery = max(0.0, drone.battery - 0.1 * dt)
