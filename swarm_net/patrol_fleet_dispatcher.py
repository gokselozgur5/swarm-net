"""Assign battery-legal UAVs to unclaimed patrol sectors."""

from dataclasses import dataclass
import math
from typing import Optional, Sequence

from swarm_net.patrol_battery_gate import (
    evaluate_patrol_battery,
    BatteryGateConfig,
    BatteryGateInput,
    PatrolBatteryDecision,
)
from swarm_net.patrol_sector_scorer import (
    select_best,
    SectorCandidate,
    SectorScorerConfig,
)


@dataclass(frozen=True)
class FleetUav:
    uav_id: int
    current_soc: float
    distance_home_m: float
    headwind_factor: float


@dataclass(frozen=True)
class PatrolSector:
    sector_id: int
    age_s: float
    priority: float


@dataclass(frozen=True)
class UavSectorLeg:
    uav_id: int
    sector_id: int
    distance_m: float


@dataclass(frozen=True)
class FleetAssignment:
    uav_id: int
    decision: PatrolBatteryDecision
    required_rth_soc: float
    margin_soc: float
    sector_id: Optional[int]
    score: Optional[float]


def _finite_non_neg(value: float, name: str) -> None:
    if not math.isfinite(value) or value < 0.0:
        raise ValueError(f"{name} must be finite and >= 0.0")


def dispatch_patrol_fleet(
    battery: BatteryGateConfig,
    scorer: SectorScorerConfig,
    uavs: Sequence[FleetUav],
    sectors: Sequence[PatrolSector],
    legs: Sequence[UavSectorLeg],
) -> list[FleetAssignment]:
    select_best(scorer, [])
    evaluate_patrol_battery(
        battery,
        BatteryGateInput(current_soc=1.0, distance_home_m=0.0, headwind_factor=1.0),
    )

    seen_uavs: set[int] = set()
    for uav in uavs:
        if uav.uav_id in seen_uavs:
            raise ValueError(f"duplicate uav_id {uav.uav_id}")
        seen_uavs.add(uav.uav_id)

    sector_by_id: dict[int, PatrolSector] = {}
    for sector in sectors:
        _finite_non_neg(sector.age_s, "age_s")
        _finite_non_neg(sector.priority, "priority")
        if sector.sector_id in sector_by_id:
            raise ValueError(f"duplicate sector_id {sector.sector_id}")
        sector_by_id[sector.sector_id] = sector

    leg_m: dict[tuple[int, int], float] = {}
    for leg in legs:
        if leg.uav_id not in seen_uavs:
            raise ValueError(f"unknown uav_id {leg.uav_id}")
        if leg.sector_id not in sector_by_id:
            raise ValueError(f"unknown sector_id {leg.sector_id}")
        _finite_non_neg(leg.distance_m, "distance_m")
        key = (leg.uav_id, leg.sector_id)
        if key in leg_m:
            raise ValueError(f"duplicate leg {leg.uav_id} {leg.sector_id}")
        leg_m[key] = leg.distance_m

    claimed: set[int] = set()
    out: list[FleetAssignment] = []
    for uav in sorted(uavs, key=lambda item: item.uav_id):
        gate = evaluate_patrol_battery(
            battery,
            BatteryGateInput(
                current_soc=uav.current_soc,
                distance_home_m=uav.distance_home_m,
                headwind_factor=uav.headwind_factor,
            ),
        )
        sector_id: Optional[int] = None
        score: Optional[float] = None
        if gate.decision is PatrolBatteryDecision.CONTINUE_PATROL:
            candidates = [
                SectorCandidate(
                    sector_id=sector.sector_id,
                    age_s=sector.age_s,
                    priority=sector.priority,
                    distance_m=leg_m[(uav.uav_id, sector.sector_id)],
                )
                for sector in sectors
                if sector.sector_id not in claimed
                and (uav.uav_id, sector.sector_id) in leg_m
            ]
            best = select_best(scorer, candidates)
            if best is not None:
                claimed.add(best.sector_id)
                sector_id = best.sector_id
                score = best.score
        out.append(
            FleetAssignment(
                uav_id=uav.uav_id,
                decision=gate.decision,
                required_rth_soc=gate.required_rth_soc,
                margin_soc=gate.margin_soc,
                sector_id=sector_id,
                score=score,
            )
        )
    return out
