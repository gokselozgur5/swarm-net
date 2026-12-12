"""Decentralized auction task allocation and automatic failover."""

import math
from typing import Dict, Optional

from swarm_net.models import DroneState, Task, _opened_number


def named_drone(drones: Dict[str, DroneState], name) -> DroneState | None:
    """Return the drone stored under a real name."""
    if not isinstance(name, str) or not name:
        return None
    drone = drones.get(name)
    if isinstance(drone, DroneState):
        return drone
    for drone in drones.values():
        if isinstance(drone, DroneState) and drone.drone_id == name:
            return drone
    return None


def key_is_usable(key) -> bool:
    """Return True when a task map key can be stored and looked up."""
    if key is None or isinstance(key, bool):
        return False
    if isinstance(key, str):
        return bool(key)
    try:
        hash(key)
    except TypeError:
        return False
    return True


def storage_key(tasks: Dict[str, Task], task: Task):
    """Return the dict key that holds this task object."""
    for key, value in tasks.items():
        if value is task and key_is_usable(key):
            return key
    return None


class SwarmCoordinator:
    """Computes local auction bids and recovers tasks from failed drones."""

    def __init__(self, heartbeat_timeout: float = 3.0) -> None:
        self.heartbeat_timeout = heartbeat_timeout

    def reclaim_stale_tasks(
        self,
        drones: Dict[str, DroneState],
        tasks: Dict[str, Task],
        now: float,
    ) -> int:
        """Release tasks held by dead or timed-out drones."""
        opened = _opened_number(self.heartbeat_timeout)
        if (
            isinstance(opened, bool)
            or not isinstance(opened, (int, float))
            or not math.isfinite(opened)
        ):
            raise ValueError("heartbeat_timeout must be finite")
        reclaimed = 0
        for task in tasks.values():
            if not isinstance(task, Task) or task.is_done() or task.assigned_to is None:
                continue
            owner = named_drone(drones, task.assigned_to)
            beat = _opened_number(owner.last_heartbeat) if owner is not None else None
            aged = (
                isinstance(beat, (int, float))
                and not isinstance(beat, bool)
                and math.isfinite(beat)
                and (now - beat) > opened
            )
            unnamed = owner is not None and owner.drone_id != task.assigned_to
            if owner is None or not owner.is_alive() or unnamed or aged:
                key = storage_key(tasks, task)
                if owner is not None and key is not None and owner.active_task_id == key:
                    owner.active_task_id = None
                task.assigned_to = None
                reclaimed += 1
        return reclaimed

    def allocate_tasks(
        self,
        drones: Dict[str, DroneState],
        tasks: Dict[str, Task],
        jammed: set[str] | None = None,
    ) -> int:
        """Assign unassigned tasks to the lowest-cost available drone."""
        assigned = 0
        paired: dict[int, list] = {}
        for key, task in tasks.items():
            if not isinstance(task, Task) or not task.priority_is_real() or not task.order_id_is_real():
                continue
            slot = paired.get(id(task))
            if slot is None:
                paired[id(task)] = [key if key_is_usable(key) else None, task]
            elif slot[0] is None and key_is_usable(key):
                slot[0] = key
        ordered = sorted(paired.values(), key=lambda pair: (-pair[1].priority, pair[1].task_id))
        for key, task in ordered:
            if task.is_done() or task.assigned_to is not None or not task.target_is_finite():
                continue
            winner: Optional[DroneState] = self._best_bidder(drones, task, jammed)
            if winner is not None and key is not None:
                task.assigned_to = winner.drone_id
                winner.active_task_id = key
                assigned += 1
        return assigned

    def _best_bidder(
        self,
        drones: Dict[str, DroneState],
        task: Task,
        jammed: set[str] | None = None,
    ) -> Optional[DroneState]:
        blocked = jammed or set()
        candidates = []
        for drone in drones.values():
            charge = drone.charge() if isinstance(drone, DroneState) else None
            if (
                isinstance(drone, DroneState)
                and drone.is_alive()
                and drone.name_is_real()
                and drone.position_is_finite()
                and drone.drone_id not in blocked
                and drone.active_task_id is None
                and charge is not None
                and charge > 10.0
            ):
                candidates.append(drone)
        if not candidates:
            return None
        return min(
            candidates,
            key=lambda d: (d.position.distance_to(task.target) / max(d.battery, 1.0), d.drone_id),
        )
