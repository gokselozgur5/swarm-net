"""Multi-step virtual swarm simulation runner."""

import math
from typing import Dict

from swarm_net.coordinator import SwarmCoordinator, key_is_usable, named_drone, storage_key
from swarm_net.geofence import GeofenceBounds, GeofenceManager, NoFlyBox, NoFlyCylinder
from swarm_net.mesh import MeshNetwork
from swarm_net.models import DroneState, Task, Vec3, _opened_number
from swarm_net.orca_step import AgentState, orca_step


def _finite_point(value):
    """Return a finite point from a Vec3, three numbers, or x/y/z fields."""
    while True:
        if isinstance(value, (list, tuple)) and len(value) == 1:
            value = value[0]
        elif isinstance(value, (set, frozenset)) and len(value) == 1:
            value = next(iter(value))
        else:
            break
    if isinstance(value, Vec3) and value.is_finite():
        return value
    coords = None
    if isinstance(value, Vec3):
        coords = tuple(_opened_number(item) for item in (value.x, value.y, value.z))
    elif isinstance(value, (list, tuple)) and len(value) == 3:
        coords = tuple(_opened_number(item) for item in value)
    elif isinstance(value, dict):
        coords = tuple(_opened_number(value.get(name)) for name in ("x", "y", "z"))
    if coords is not None and all(
        not isinstance(item, bool) and isinstance(item, (int, float)) and math.isfinite(item) for item in coords
    ):
        return Vec3(coords[0], coords[1], coords[2])
    return None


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

    def _each_drone(self):
        for drone in self.drones.values():
            if isinstance(drone, DroneState):
                yield drone

    def _fence(self) -> GeofenceManager | None:
        fence = self.geofence
        while True:
            if isinstance(fence, (list, tuple)) and len(fence) == 1:
                fence = fence[0]
            elif isinstance(fence, (set, frozenset)) and len(fence) == 1:
                fence = next(iter(fence))
            else:
                break
        if fence is not self.geofence:
            self.geofence = fence
        if isinstance(self.geofence, GeofenceManager):
            return self.geofence
        if isinstance(self.geofence, (NoFlyCylinder, NoFlyBox)):
            return GeofenceManager(zones=self.geofence)
        if isinstance(self.geofence, GeofenceBounds):
            return GeofenceManager(bounds=self.geofence)
        if isinstance(self.geofence, (list, tuple, set, frozenset)):
            return GeofenceManager(zones=self.geofence)
        if isinstance(self.geofence, dict):
            made = GeofenceManager(bounds=self.geofence)
            if made._real_bounds() is not None:
                return made
            made = GeofenceManager(zones=self.geofence)
            if made._real_zones():
                return made
        return None

    def _read_targets(self) -> None:
        for task in self.tasks.values():
            if not isinstance(task, Task):
                continue
            point = _finite_point(task.target)
            if point is not None:
                task.target = point

    def _normalize_observations(self) -> None:
        for drone in self._each_drone():
            if isinstance(drone.alive, (list, tuple, set, frozenset)) and drone.is_alive():
                drone.alive = True
            if isinstance(drone.battery, (list, tuple, set, frozenset)):
                charge = drone.charge()
                if charge is not None:
                    drone.battery = charge
            point = _finite_point(drone.position)
            if point is not None:
                drone.position = point

    def _name_is_jammed(self, name) -> bool:
        jammed = self.mesh.jammed_nodes
        return isinstance(jammed, set) and isinstance(name, str) and bool(name) and name in jammed

    def step(self, dt: float = 1.0) -> None:
        """Advance simulation by a finite, non-negative duration."""
        dt = _opened_number(dt)
        if isinstance(dt, bool) or not isinstance(dt, (int, float)) or not math.isfinite(dt) or dt < 0.0:
            raise ValueError("dt must be a finite, non-negative number")
        if dt > 1.0 and dt - 1.0 == dt:
            raise ValueError("dt cannot be split into one-second slices")
        speed = _opened_number(self.speed_mps)
        if (
            isinstance(speed, bool)
            or not isinstance(speed, (int, float))
            or not math.isfinite(speed)
            or speed < 0.0
        ):
            raise ValueError("speed_mps must be a finite, non-negative number")
        self.speed_mps = speed
        coordinator = self.coordinator
        while True:
            if isinstance(coordinator, (list, tuple)) and len(coordinator) == 1:
                coordinator = coordinator[0]
            elif isinstance(coordinator, (set, frozenset)) and len(coordinator) == 1:
                coordinator = next(iter(coordinator))
            else:
                break
        if coordinator is not self.coordinator:
            self.coordinator = coordinator
        timeout = _opened_number(self.coordinator.heartbeat_timeout)
        if (
            isinstance(timeout, bool)
            or not isinstance(timeout, (int, float))
            or not math.isfinite(timeout)
            or timeout < 0.0
        ):
            raise ValueError("heartbeat_timeout must be a finite, non-negative number")
        self.coordinator.heartbeat_timeout = timeout
        tasks = self.tasks
        while isinstance(tasks, (list, tuple)) and len(tasks) == 1:
            tasks = tasks[0]
        if tasks is not self.tasks:
            self.tasks = tasks
        if not isinstance(self.tasks, dict):
            raise ValueError("tasks must be a map")
        for key, task in list(self.tasks.items()):
            opened = task
            while isinstance(opened, (list, tuple)) and len(opened) == 1:
                opened = opened[0]
            if opened is not task:
                self.tasks[key] = opened
        drones = self.drones
        while isinstance(drones, (list, tuple)) and len(drones) == 1:
            drones = drones[0]
        if drones is not self.drones:
            self.drones = drones
        if not isinstance(self.drones, dict):
            raise ValueError("drones must be a map")
        for key, drone in list(self.drones.items()):
            opened = drone
            while isinstance(opened, (list, tuple)) and len(opened) == 1:
                opened = opened[0]
            if opened is not drone:
                self.drones[key] = opened
        mesh = self.mesh
        while True:
            if isinstance(mesh, (list, tuple)) and len(mesh) == 1:
                mesh = mesh[0]
            elif isinstance(mesh, (set, frozenset)) and len(mesh) == 1:
                mesh = next(iter(mesh))
            else:
                break
        if mesh is not self.mesh:
            self.mesh = mesh
        if not isinstance(self.mesh, MeshNetwork):
            raise ValueError("mesh must be a network")
        clock = _opened_number(self.sim_time)
        if isinstance(clock, bool) or not isinstance(clock, (int, float)) or not math.isfinite(clock):
            raise ValueError("simulation clock must stay finite")
        advanced = clock + dt
        if not math.isfinite(advanced):
            raise ValueError("simulation clock must stay finite")
        self.sim_time = advanced
        self._read_targets()
        self._normalize_observations()
        self.mesh.discover_neighbors(self.drones)
        self._deliver_pending_mission()
        self.coordinator.reclaim_stale_tasks(self.drones, self.tasks, self.sim_time)
        self._release_nonfinite_orders()
        self._release_lost_positions()
        self._release_spent_orders()
        self._release_blocked_orders(dt)
        self._drop_blank_active()
        self._release_for_higher_priority()
        self._adopt_replaced_orders()
        self._release_unwalked_orders()
        self._release_jammed_orders()
        self._release_dead_walkers()
        self.coordinator.allocate_tasks(self.drones, self.tasks, self.mesh.jammed_nodes)
        for drone in self._each_drone():
            heard = not self._name_is_jammed(drone.drone_id) and (
                bool(drone.neighbors) or drone.active_task_id is not None
            )
            if drone.is_alive() and heard:
                drone.last_heartbeat = self.sim_time
        self._keep_closer_walker()
        self._move_drones(dt)

    def _closest_named(self, name, target):
        """Return the closest live drone of this name."""
        found = []
        for drone in self._each_drone():
            charge = drone.charge()
            if (
                drone.drone_id == name
                and drone.is_alive()
                and drone.position_is_finite()
                and charge is not None
                and charge > 0.0
                and not self._name_is_jammed(drone.drone_id)
            ):
                found.append(drone)
        if not found or not isinstance(target, Vec3) or not target.is_finite():
            return named_drone(self.drones, name)
        return min(found, key=lambda drone: (drone.position.distance_to(target), drone.drone_id))

    def _deliver_pending_mission(self) -> None:
        """Hand a pending order to the named drone unless that drone is jammed."""
        pending = self.mesh.pending_mission
        opened = pending
        while isinstance(opened, (list, tuple)) and len(opened) == 1:
            opened = opened[0]
        if opened is not pending:
            pending = opened
            self.mesh.pending_mission = pending
        if not isinstance(pending, dict) or not pending:
            return
        for stored_id, task in list(pending.items()):
            drone_id = stored_id
            while True:
                if isinstance(drone_id, tuple) and len(drone_id) == 1:
                    drone_id = drone_id[0]
                elif isinstance(drone_id, (set, frozenset)) and len(drone_id) == 1:
                    drone_id = next(iter(drone_id))
                else:
                    break
            opened = task
            while isinstance(opened, (list, tuple)) and len(opened) == 1:
                opened = opened[0]
            if opened is not task:
                task = opened
                pending[stored_id] = task
            if isinstance(task, Task):
                point = _finite_point(task.target)
                if point is not None:
                    task.target = point
            if not isinstance(task, Task) or task.is_done() or not task.target_is_finite() or not task.order_id_is_real():
                del pending[stored_id]
                continue
            drone = self.drones.get(drone_id)
            if not isinstance(drone, DroneState):
                drone = self._closest_named(drone_id, task.target)
            if drone is None or not drone.is_alive():
                if task.assigned_to in (None, drone_id):
                    task.assigned_to = None
                self.tasks[task.task_id] = task
                del pending[stored_id]
                continue
            name = drone.drone_id if drone.name_is_real() else drone_id
            if self._name_is_jammed(name):
                if drone.active_task_id == task.task_id:
                    drone.active_task_id = None
                if task.assigned_to == name:
                    task.assigned_to = None
                self.tasks.setdefault(task.task_id, task)
                continue
            holder = named_drone(self.drones, task.assigned_to)
            charge = holder.charge() if holder is not None else None
            if (
                holder is not None
                and holder.drone_id != name
                and holder.is_alive()
                and charge is not None
                and charge > 0.0
                and not self._name_is_jammed(holder.drone_id)
                and holder.active_task_id == task.task_id
            ):
                continue
            task.assigned_to = name
            previous_id = drone.active_task_id
            if isinstance(previous_id, str) and previous_id and previous_id != task.task_id:
                previous = self.tasks.get(previous_id)
                if previous is not None and not previous.is_done() and previous.assigned_to == name:
                    previous.assigned_to = None
            self.tasks[task.task_id] = task
            drone.active_task_id = task.task_id
            drone.last_heartbeat = self.sim_time

    def _release_nonfinite_orders(self) -> None:
        for key, task in self.tasks.items():
            if not isinstance(task, Task) or task.is_done() or task.target_is_finite():
                continue
            owner = named_drone(self.drones, task.assigned_to)
            if owner is not None and owner.active_task_id in (key, task.task_id):
                owner.active_task_id = None
            task.assigned_to = None

    def _release_lost_positions(self) -> None:
        for drone in self._each_drone():
            if drone.position_is_finite() or drone.active_task_id is None:
                continue
            task = self.tasks.get(drone.active_task_id)
            if task is not None and not task.is_done() and task.assigned_to == drone.drone_id:
                task.assigned_to = None
            drone.active_task_id = None

    def _release_unwalked_orders(self) -> None:
        for key, task in self.tasks.items():
            if not isinstance(task, Task) or task.is_done() or task.assigned_to is None:
                continue
            if any(
                drone.drone_id == task.assigned_to and drone.active_task_id == key
                for drone in self._each_drone()
            ):
                continue
            task.assigned_to = None

    def _release_jammed_orders(self) -> None:
        jammed = self.mesh.jammed_nodes
        if not isinstance(jammed, set):
            return
        for drone in self._each_drone():
            if not self._name_is_jammed(drone.drone_id) or not key_is_usable(drone.active_task_id):
                continue
            task = self.tasks.get(drone.active_task_id)
            if (
                isinstance(task, Task)
                and not task.is_done()
                and task.assigned_to == drone.drone_id
            ):
                task.assigned_to = None
            drone.active_task_id = None

    def _drop_blank_active(self) -> None:
        for drone in self._each_drone():
            active = drone.active_task_id
            if not key_is_usable(active):
                drone.active_task_id = None
                continue
            task = self.tasks.get(active)
            if isinstance(task, Task) and not task.is_done():
                continue
            drone.active_task_id = None

    def _release_for_higher_priority(self) -> None:
        jammed = self.mesh.jammed_nodes
        for task in self.tasks.values():
            if (
                not isinstance(task, Task)
                or task.is_done()
                or task.assigned_to is not None
                or not task.target_is_finite()
                or not task.priority_is_real()
                or not task.order_id_is_real()
            ):
                continue
            eligible = []
            for drone in self._each_drone():
                charge = drone.charge()
                if (
                    not drone.is_alive()
                    or not drone.name_is_real()
                    or not drone.position_is_finite()
                    or drone.drone_id in jammed
                    or charge is None
                    or charge <= 0.0
                ):
                    continue
                if drone.active_task_id is None:
                    if charge > 10.0:
                        eligible.append(drone)
                    continue
                current = self.tasks.get(drone.active_task_id)
                if (
                    current is not None
                    and not current.is_done()
                    and current.priority_is_real()
                    and current.priority < task.priority
                ):
                    eligible.append(drone)
            if not eligible:
                continue
            winner = min(
                eligible,
                key=lambda d: (d.position.distance_to(task.target) / max(d.battery, 1.0), d.drone_id),
            )
            if winner.active_task_id is None:
                continue
            current = self.tasks.get(winner.active_task_id)
            if current is not None and current.assigned_to == winner.drone_id:
                current.assigned_to = None
            winner.active_task_id = None
            key = storage_key(self.tasks, task)
            if winner.battery <= 10.0 and key is not None:
                task.assigned_to = winner.drone_id
                winner.active_task_id = key

    def _adopt_replaced_orders(self) -> None:
        for drone in self._each_drone():
            if not drone.name_is_real():
                drone.active_task_id = None
                continue
            charge = drone.charge()
            if (
                not drone.is_alive()
                or charge is None
                or charge <= 0.0
                or not drone.position_is_finite()
                or self._name_is_jammed(drone.drone_id)
                or drone.active_task_id is None
            ):
                continue
            task = self.tasks.get(drone.active_task_id)
            if task is None or task.is_done() or not task.target_is_finite():
                continue
            if task.assigned_to not in (None, drone.drone_id):
                continue
            task.assigned_to = drone.drone_id

    def _release_spent_orders(self) -> None:
        for drone in self._each_drone():
            charge = drone.charge()
            if not drone.is_alive() or (charge is not None and charge > 0.0) or drone.active_task_id is None:
                continue
            task = self.tasks.get(drone.active_task_id)
            if task is None or task.is_done() or task.assigned_to != drone.drone_id:
                continue
            task.assigned_to = None
            drone.active_task_id = None

    def _release_blocked_orders(self, dt: float) -> None:
        fence = self._fence()
        if fence is None:
            return
        for drone in self._each_drone():
            if not drone.is_alive() or drone.active_task_id is None:
                continue
            task = self.tasks.get(drone.active_task_id)
            if task is None or task.is_done() or task.assigned_to != drone.drone_id:
                continue
            nxt = self._aim_step(drone, task, dt)
            stalled = nxt == drone.position and nxt != task.target
            crosses = not fence._segment_is_safe(drone.position, nxt)
            if fence.skirting(drone.position, nxt) or fence.crawling_out(drone.position, nxt, task.target) or (
                fence.is_safe(nxt) and not stalled and (not crosses or fence.leaving(drone.position, nxt))
            ):
                continue
            task.assigned_to = None
            drone.active_task_id = None

    def _aim_step(self, drone: DroneState, task: Task, dt: float) -> Vec3:
        step_dist = self.speed_mps * dt
        aim = task.target
        fence = self._fence()
        focus = task.target
        if fence is not None:
            route = fence.reroute_waypoint(drone.position, task.target)
            if route:
                aim = route[0]
            mark = self._outside_mark(fence, task.target, drone.position)
            if mark is not None:
                aim = mark
                focus = mark
        dist = drone.position.distance_to(aim)
        if dist <= step_dist:
            straight = aim
        else:
            ratio = step_dist / dist
            straight = Vec3(
                drone.position.x + (aim.x - drone.position.x) * ratio,
                drone.position.y + (aim.y - drone.position.y) * ratio,
                drone.position.z + (aim.z - drone.position.z) * ratio,
            )
        if fence is not None and not fence.is_safe(drone.position) and fence._hits_new_zone(drone.position, straight):
            side = fence.sidestep(drone.position, task.target, step_dist)
            if side is not None:
                return side
        if fence is not None and self._goal_inside_zone(fence, task.target):
            prefix = self._closer_safe_prefix(fence, drone.position, straight, focus)
            blocked = fence._hits_new_zone(drone.position, straight) or not fence.is_safe(straight)
            side = self._closer_sidestep(fence, drone.position, focus, step_dist) if blocked else None
            drop = self._height_toward(drone.position, focus, step_dist) if blocked else None
            choice = prefix
            for cand in (side, drop):
                if cand is None or not fence.is_safe(cand) or fence._hits_new_zone(drone.position, cand):
                    continue
                if choice is None or cand.distance_to(focus) < choice.distance_to(focus):
                    choice = cand
            if choice is not None and choice.distance_to(focus) < drone.position.distance_to(focus):
                return choice
        return straight

    def _outside_mark(self, fence, goal: Vec3, start: Vec3) -> Vec3 | None:
        """Return the nearest point just outside a zone that holds the order."""
        best, best_key = None, None
        margin, gap = fence.safety_margin, 1.0e-4

        def keep(faces) -> None:
            nonlocal best, best_key
            if not faces:
                return
            pick = min(faces, key=lambda point: (round(point.distance_to(goal), 9), point.distance_to(start)))
            key = (round(pick.distance_to(goal), 9), pick.distance_to(start))
            if best is None or key < best_key:
                best, best_key = pick, key

        for zone in fence._real_zones():
            if zone.contains(start, margin):
                continue
            if isinstance(zone, NoFlyCylinder) and zone.contains(goal, margin):
                keep(self._cylinder_marks(zone, goal, start, margin, gap))
                continue
            if not isinstance(zone, NoFlyBox) or not zone.contains(goal, margin):
                continue
            lx, hx = zone._axis(zone.min_corner.x, zone.max_corner.x)
            ly, hy = zone._axis(zone.min_corner.y, zone.max_corner.y)
            lz, hz = zone._axis(zone.min_corner.z, zone.max_corner.z)
            faces = (
                Vec3(lx - margin - gap, goal.y, goal.z),
                Vec3(hx + margin + gap, goal.y, goal.z),
                Vec3(goal.x, ly - margin - gap, goal.z),
                Vec3(goal.x, hy + margin + gap, goal.z),
                Vec3(goal.x, goal.y, lz - margin - gap),
                Vec3(goal.x, goal.y, hz + margin + gap),
            )
            keep(faces)
        return best

    def _cylinder_marks(self, zone: NoFlyCylinder, goal: Vec3, start: Vec3, margin: float, gap: float) -> tuple:
        """Return points just outside a cylinder that holds the order."""
        z0, z1 = (zone.min_z, zone.max_z) if zone.min_z <= zone.max_z else (zone.max_z, zone.min_z)
        reach = zone.radius + margin + gap
        gx, gy = goal.x - zone.center_x, goal.y - zone.center_y
        span = math.hypot(gx, gy)
        if span == 0.0:
            gx, gy = start.x - zone.center_x, start.y - zone.center_y
            span = math.hypot(gx, gy)
        if span == 0.0:
            gx, gy, span = 0.0, -1.0, 1.0
        marks = [Vec3(zone.center_x + gx / span * reach, zone.center_y + gy / span * reach, goal.z)]
        if math.isfinite(z0):
            marks.append(Vec3(goal.x, goal.y, z0 - margin - gap))
        if math.isfinite(z1):
            marks.append(Vec3(goal.x, goal.y, z1 + margin + gap))
        return tuple(marks)

    def _goal_inside_zone(self, fence, goal: Vec3) -> bool:
        """Return True when the order sits inside a no-fly zone."""
        margin = fence.safety_margin
        return any(zone.contains(goal, margin) for zone in fence._real_zones())

    def _closer_sidestep(self, fence, start: Vec3, goal: Vec3, step_dist: float) -> Vec3 | None:
        """Return the safe sidestep, at the length nearest the order, that gets closer."""
        span = start.distance_to(goal)
        cap = step_dist if step_dist < span else span
        best = None
        for deg in range(0, 360, 15):
            rad = math.radians(deg)
            ux, uy = math.cos(rad), math.sin(rad)
            along = (goal.x - start.x) * ux + (goal.y - start.y) * uy
            if along <= 0.0:
                continue
            if along > cap:
                along = cap
            cand = Vec3(start.x + ux * along, start.y + uy * along, start.z)
            if not fence.is_safe(cand) or fence._hits_new_zone(start, cand):
                continue
            if best is None or cand.distance_to(goal) < best.distance_to(goal):
                best = cand
        return best

    def _height_toward(self, start: Vec3, goal: Vec3, step_dist: float) -> Vec3 | None:
        """Return a vertical step toward the order's height."""
        dz = goal.z - start.z
        span = abs(dz)
        if span == 0.0:
            return None
        if span > step_dist:
            dz = step_dist if dz > 0.0 else -step_dist
        return Vec3(start.x, start.y, start.z + dz)

    def _closer_safe_prefix(self, fence, start: Vec3, end: Vec3, goal: Vec3) -> Vec3 | None:
        """Return the farthest safe point on the segment that is closer to the goal."""
        if fence.is_safe(end) and fence._segment_is_safe(start, end):
            return None
        lo, hi = 0.0, 1.0
        best = None
        for _ in range(24):
            mid = (lo + hi) * 0.5
            cand = Vec3(
                start.x + (end.x - start.x) * mid,
                start.y + (end.y - start.y) * mid,
                start.z + (end.z - start.z) * mid,
            )
            if fence.is_safe(cand) and fence._segment_is_safe(start, cand):
                best = cand
                lo = mid
            else:
                hi = mid
        if best is not None and best.distance_to(goal) < start.distance_to(goal):
            return best
        return None

    def _release_dead_walkers(self) -> None:
        """A dead drone drops an order unless a live namesake is already walking it."""
        for drone in self._each_drone():
            if drone.is_alive():
                continue
            active = drone.active_task_id
            drone.active_task_id = None
            if not key_is_usable(active):
                continue
            task = self.tasks.get(active)
            if not isinstance(task, Task) or task.is_done() or task.assigned_to != drone.drone_id:
                continue
            if any(
                other.is_alive() and other.drone_id == drone.drone_id and other.active_task_id == active
                for other in self._each_drone()
            ):
                continue
            task.assigned_to = None

    def _keep_closer_walker(self) -> None:
        """One order has one walker: the drone closest to its target."""
        groups: dict = {}
        for drone in self._each_drone():
            active = drone.active_task_id
            if not key_is_usable(active):
                continue
            task = self.tasks.get(active)
            if not isinstance(task, Task) or task.is_done() or not task.target_is_finite():
                continue
            if drone.drone_id != task.assigned_to:
                continue
            groups.setdefault(active, []).append(drone)
        jammed = self.mesh.jammed_nodes if isinstance(self.mesh.jammed_nodes, set) else set()
        for active, group in groups.items():
            if len(group) < 2:
                continue
            task = self.tasks.get(active)
            def flyable(drone: DroneState) -> bool:
                charge = drone.charge()
                return (
                    drone.is_alive()
                    and drone.position_is_finite()
                    and charge is not None
                    and charge > 0.0
                    and drone.drone_id not in jammed
                )
            flying = [drone for drone in group if flyable(drone)]
            if not flying:
                continue
            keeper = min(flying, key=lambda drone: (drone.position.distance_to(task.target), drone.drone_id))
            for drone in group:
                if drone is not keeper:
                    drone.active_task_id = None

    def _move_drones(self, dt: float) -> None:
        while dt > 1.0:
            self._move_drones(1.0)
            dt -= 1.0
        if dt == 0:
            return
        movers = []
        idles = []
        for drone in self._each_drone():
            charge = drone.charge()
            if (
                not drone.is_alive()
                or charge is None
                or charge <= 0.0
                or not drone.position_is_finite()
            ):
                continue
            velocity = drone.velocity
            if not isinstance(velocity, Vec3) or not velocity.is_finite():
                velocity = Vec3(0.0, 0.0, 0.0)
            if self._name_is_jammed(drone.drone_id) or drone.active_task_id is None:
                velocity = Vec3(0.0, 0.0, 0.0)
                drone.velocity = velocity
                idles.append(
                    AgentState(drone.position, velocity, Vec3(0.0, 0.0, 0.0), 0.5, self.speed_mps)
                )
                continue
            task = self.tasks.get(drone.active_task_id)
            if task is None or task.is_done():
                drone.active_task_id = None
                continue
            if task.assigned_to != drone.drone_id or not task.target_is_finite():
                continue
            movers.append((drone, task, drone.position, velocity))
        plans = []
        aimed = []
        for drone, task, position, velocity in movers:
            aim = self._aim_step(drone, task, dt)
            preferred = Vec3(0.0, 0.0, 0.0) if dt == 0 else Vec3(
                (aim.x - position.x) / dt,
                (aim.y - position.y) / dt,
                (aim.z - position.z) / dt,
            )
            aimed.append((drone, task, position, velocity, aim, preferred))
        for index, (drone, task, position, velocity, aim, preferred) in enumerate(aimed):
            neighbors = [
                AgentState(other_pos, other_vel, other_pref, 0.5, self.speed_mps)
                for other_index, (_, _, other_pos, other_vel, _, other_pref) in enumerate(aimed)
                if other_index != index
            ]
            neighbors.extend(idles)
            flown = orca_step(
                AgentState(position, velocity, preferred, 0.5, self.speed_mps),
                neighbors,
                1.5,
            )
            if flown == preferred:
                candidate = aim
            else:
                candidate = Vec3(
                    position.x + flown.x * dt,
                    position.y + flown.y * dt,
                    position.z + flown.z * dt,
                )
            plans.append((drone, task, candidate, flown))
        for drone, task, nxt, flown in plans:
            fence = self._fence()
            if fence is not None and (
                not fence.is_safe(nxt)
                or not fence._segment_is_safe(drone.position, nxt)
            ) and not fence.leaving(drone.position, nxt) and not fence.crawling_out(drone.position, nxt, task.target) and not fence.skirting(drone.position, nxt):
                bounds = fence._real_bounds()
                outside = bounds is not None and bounds.clamp(drone.position) != drone.position
                blocked = not fence._segment_is_safe(drone.position, nxt) or any(
                    zone.contains(nxt, fence.safety_margin) for zone in fence._real_zones()
                )
                if not outside or blocked:
                    continue
            drone.position = nxt
            drone.velocity = flown
            if nxt == task.target and (fence is None or fence.is_safe(nxt)):
                task.completed = True
                drone.active_task_id = None
            drone.battery = max(0.0, drone.battery - 0.1 * dt)
