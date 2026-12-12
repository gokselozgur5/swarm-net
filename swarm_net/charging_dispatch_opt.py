"""Priority-weighted low-battery drone-to-dock dispatch optimizer."""

from dataclasses import dataclass, field
import math


@dataclass(frozen=True)
class DroneChargeDemand:
    drone_id: int
    pos: tuple[float, float]
    soc: float
    priority: float


@dataclass(frozen=True)
class ChargingDock:
    dock_id: int
    pos: tuple[float, float]
    available_slots: int


@dataclass(frozen=True)
class DispatchConfig:
    travel_weight: float = 1.0
    urgency_weight: float = 10.0
    max_soc: float = 0.35


@dataclass(frozen=True)
class DispatchAssignment:
    drone_id: int
    dock_id: int
    cost: float


@dataclass
class DispatchPlan:
    assignments: list[DispatchAssignment] = field(default_factory=list)
    unassigned_drones: list[int] = field(default_factory=list)
    total_cost: float = 0.0


def _is_finite_pair(pos: tuple[float, float]) -> bool:
    return math.isfinite(pos[0]) and math.isfinite(pos[1])


def pair_cost(d: DroneChargeDemand, dock: ChargingDock, cfg: DispatchConfig) -> float:
    if d.priority < 0.0:
        raise ValueError("priority must be non-negative")
    if d.soc < 0.0:
        raise ValueError("soc must be non-negative")
    if d.soc > 1.0:
        raise ValueError("soc must not exceed 1")
    dist = math.hypot(d.pos[0] - dock.pos[0], d.pos[1] - dock.pos[1])
    urgency = (1.0 - min(max(d.soc, 0.0), 1.0)) * max(d.priority, 0.0)
    return cfg.travel_weight * dist + cfg.urgency_weight * urgency


def optimize_charging_dispatch(
    demands: list[DroneChargeDemand],
    docks: list[ChargingDock],
    cfg: DispatchConfig | None = None,
) -> DispatchPlan:
    cfg = cfg or DispatchConfig()
    if not (
        math.isfinite(cfg.travel_weight)
        and math.isfinite(cfg.urgency_weight)
        and math.isfinite(cfg.max_soc)
    ):
        raise ValueError("dispatch config must be finite")
    slots: list[tuple[int, tuple[float, float], int]] = [
        (k.dock_id, k.pos, k.available_slots)
        for k in docks
        if k.available_slots > 0 and _is_finite_pair(k.pos)
    ]
    valid = [
        d for d in demands
        if _is_finite_pair(d.pos) and math.isfinite(d.soc) and math.isfinite(d.priority) and d.soc <= cfg.max_soc
    ]
    valid.sort(key=lambda d: (-((1.0 - min(max(d.soc, 0.0), 1.0)) * max(d.priority, 0.0)), d.drone_id))
    plan = DispatchPlan()
    for d in valid:
        best: tuple[int, int, float] | None = None
        for idx, (dock_id, pos, rem) in enumerate(slots):
            if rem <= 0:
                continue
            cost = pair_cost(d, ChargingDock(dock_id, pos, rem), cfg)
            if best is None or (cost, dock_id) < (best[2], best[1]):
                best = (idx, dock_id, cost)
        if best is not None:
            slot_idx, chosen_dock, chosen_cost = best
            held_id, held_pos, held_rem = slots[slot_idx]
            slots[slot_idx] = (held_id, held_pos, held_rem - 1)
            plan.total_cost += chosen_cost
            plan.assignments.append(DispatchAssignment(d.drone_id, chosen_dock, chosen_cost))
        else:
            plan.unassigned_drones.append(d.drone_id)
    return plan
