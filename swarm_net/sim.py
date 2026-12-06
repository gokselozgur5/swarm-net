"""Multi-step virtual swarm simulation runner."""

import math
from typing import Dict

from swarm_net.coordinator import SwarmCoordinator
from swarm_net.geofence import GeofenceManager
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
        geofence: GeofenceManager | None = None,
    ) -> None:
        self.drones = drones
        self.tasks = tasks
        self.mesh = mesh or MeshNetwork()
        self.coordinator = coordinator or SwarmCoordinator()
        self.speed_mps = speed_mps
        self.geofence = geofence
        self.sim_time = 0.0

    def step(self, dt: float = 1.0) -> None:
        """Advance simulation by a finite, non-negative duration."""
        if isinstance(dt, bool) or not isinstance(dt, (int, float)) or not math.isfinite(dt) or dt < 0.0:
            raise ValueError("dt must be a finite, non-negative number")
        advanced = self.sim_time + dt
        if not math.isfinite(advanced):
            raise ValueError("simulation clock must stay finite")
        self.sim_time = advanced
        self.mesh.discover_neighbors(self.drones)
        self._deliver_pending_mission()
        self.coordinator.reclaim_stale_tasks(self.drones, self.tasks, self.sim_time)
        self.coordinator.allocate_tasks(self.drones, self.tasks, self.mesh.jammed_nodes)
        for drone in self.drones.values():
            heard = drone.drone_id not in self.mesh.jammed_nodes and (
                bool(drone.neighbors) or drone.active_task_id is not None
            )
            if drone.alive and heard:
                drone.last_heartbeat = self.sim_time
        self._move_drones(dt)

    def _deliver_pending_mission(self) -> None:
        """Hand the one pending mission to drones with a live link this step."""
        pending = self.mesh.pending_mission
        if not pending:
            return
        for drone_id, task in list(pending.items()):
            if task.completed:
                del pending[drone_id]
                continue
            drone = self.drones.get(drone_id)
            if drone is None or not drone.alive:
                continue
            task.assigned_to = drone_id
            if drone_id in self.mesh.jammed_nodes or not self._has_live_link(drone):
                if drone.active_task_id == task.task_id:
                    drone.active_task_id = None
                continue
            previous_id = drone.active_task_id
            if previous_id and previous_id != task.task_id:
                previous = self.tasks.get(previous_id)
                if previous is not None and not previous.completed and previous.assigned_to == drone_id:
                    previous.assigned_to = None
            self.tasks[task.task_id] = task
            drone.active_task_id = task.task_id

    def _has_live_link(self, drone: DroneState) -> bool:
        return any(
            other.alive and other.drone_id != drone.drone_id
            and drone.position.distance_to(other.position) <= self.mesh.comm_range
            for other in self.drones.values()
        )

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
            aim = task.target
            if self.geofence is not None:
                route = self.geofence.reroute_waypoint(drone.position, task.target)
                if route:
                    aim = route[0]
            dist = drone.position.distance_to(aim)
            if dist <= step_dist:
                drone.position = aim
                if aim == task.target:
                    task.completed = True
                    drone.active_task_id = None
            else:
                ratio = step_dist / dist
                drone.position = Vec3(
                    drone.position.x + (aim.x - drone.position.x) * ratio,
                    drone.position.y + (aim.y - drone.position.y) * ratio,
                    drone.position.z + (aim.z - drone.position.z) * ratio,
                )
            drone.battery = max(0.0, drone.battery - 0.1 * dt)
