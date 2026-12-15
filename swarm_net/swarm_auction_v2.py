"""Multi-item combinatorial task bundle auction with travel and battery costs."""

from __future__ import annotations

from dataclasses import dataclass
from itertools import combinations, permutations
import math
from typing import Sequence

from swarm_net.models import Vec3


def _require_non_neg(name: str, value: float) -> None:
    if not math.isfinite(value) or value < 0.0:
        raise ValueError(f"{name} must be finite and >= 0")


@dataclass(frozen=True)
class AuctionConfig:
    """Cost weights and feasibility limits for combinatorial bundle auctions."""

    travel_cost_weight: float = 1.0
    battery_penalty_weight: float = 25.0
    min_reserve_battery: float = 15.0
    energy_per_meter: float = 0.05
    max_bundle_size: int = 3

    def __post_init__(self) -> None:
        _require_non_neg("travel_cost_weight", self.travel_cost_weight)
        _require_non_neg("battery_penalty_weight", self.battery_penalty_weight)
        _require_non_neg("energy_per_meter", self.energy_per_meter)
        _require_non_neg("min_reserve_battery", self.min_reserve_battery)
        if self.min_reserve_battery >= 100.0:
            raise ValueError("min_reserve_battery must be < 100.0")
        if self.max_bundle_size < 1:
            raise ValueError("max_bundle_size must be >= 1")


@dataclass(frozen=True)
class AuctionTask:
    """Task item with spatial location, reward, and energy demand."""

    task_id: str
    position: Vec3
    reward: float
    energy_cost: float = 2.0
    required_capability: str | None = None

    def __post_init__(self) -> None:
        if not self.task_id or not self.task_id.strip():
            raise ValueError("task_id must be non-empty")
        _require_non_neg("reward", self.reward)
        if self.reward <= 0.0:
            raise ValueError("reward must be > 0")
        _require_non_neg("energy_cost", self.energy_cost)


@dataclass(frozen=True)
class AuctionAgent:
    """Autonomous bidder with position, battery state, and capabilities."""

    agent_id: str
    position: Vec3
    battery: float = 100.0
    alive: bool = True
    capabilities: frozenset[str] = frozenset()

    def __post_init__(self) -> None:
        if not self.agent_id or not self.agent_id.strip():
            raise ValueError("agent_id must be non-empty")
        _require_non_neg("battery", self.battery)
        if self.battery > 100.0:
            raise ValueError("battery must be <= 100.0")


@dataclass(frozen=True)
class BundleBid:
    """Evaluated agent bid for an ordered bundle of tasks."""

    agent_id: str
    task_ids: tuple[str, ...]
    travel_distance: float
    battery_used: float
    total_cost: float
    total_reward: float
    net_value: float


@dataclass(frozen=True)
class AuctionResult:
    """Conflict-free combinatorial auction outcome and aggregate metrics."""

    winning_bids: tuple[BundleBid, ...]
    assignments: dict[str, tuple[str, ...]]
    task_owners: dict[str, str]
    unassigned_tasks: tuple[str, ...]
    total_net_value: float
    total_cost: float
    total_reward: float


def route_distance(start: Vec3, tasks: Sequence[AuctionTask]) -> float:
    """Compute sequential Euclidean travel distance from start through ordered tasks."""
    if not tasks:
        return 0.0
    segs = []
    cursor = start
    for task in tasks:
        segs.append(cursor.distance_to(task.position))
        cursor = task.position
    total = sum(segs)
    if min(segs) == max(segs):
        total = min(segs) * len(segs)
    return total


def order_bundle_tasks(start: Vec3, tasks: Sequence[AuctionTask]) -> tuple[AuctionTask, ...]:
    """Order a task bundle to minimize travel distance from the agent start position."""
    if len(tasks) <= 1:
        return tuple(tasks)
    if len(tasks) <= 4:
        return min(
            permutations(tasks),
            key=lambda seq: (route_distance(start, seq), tuple(t.task_id for t in seq)),
        )
    remaining = sorted(tasks, key=lambda t: t.task_id)
    ordered: list[AuctionTask] = []
    cursor = start
    while remaining:
        nxt = min(remaining, key=lambda t: (cursor.distance_to(t.position), t.task_id))
        ordered.append(nxt)
        remaining.remove(nxt)
        cursor = nxt.position
    return tuple(ordered)


def evaluate_bundle(
    agent: AuctionAgent,
    tasks: Sequence[AuctionTask],
    config: AuctionConfig | None = None,
) -> BundleBid | None:
    """Evaluate a feasible bundle bid with travel cost and low-battery penalty."""
    cfg = config or AuctionConfig()
    if not math.isfinite(cfg.max_bundle_size):
        raise ValueError("max_bundle_size must be finite")
    if not agent.alive or not tasks or len(tasks) > cfg.max_bundle_size:
        return None
    if len({t.task_id for t in tasks}) != len(tasks):
        return None
    if any(t.required_capability is not None and t.required_capability not in agent.capabilities for t in tasks):
        return None
    ordered = order_bundle_tasks(agent.position, tasks)
    dist = route_distance(agent.position, ordered)
    battery_used = dist * cfg.energy_per_meter + sum(t.energy_cost for t in ordered)
    remaining = agent.battery - battery_used
    if remaining < cfg.min_reserve_battery:
        return None
    if agent.battery < 1.0:
        raise ValueError("battery must be at least 1")
    depletion_ratio = battery_used / max(agent.battery, 1.0)
    battery_penalty = cfg.battery_penalty_weight * depletion_ratio * (100.0 / max(remaining, 1.0))
    total_cost = dist * cfg.travel_cost_weight + battery_penalty
    total_reward = sum(t.reward for t in ordered)
    return BundleBid(
        agent_id=agent.agent_id,
        task_ids=tuple(t.task_id for t in ordered),
        travel_distance=dist,
        battery_used=battery_used,
        total_cost=total_cost,
        total_reward=total_reward,
        net_value=total_reward - total_cost,
    )


def generate_agent_bids(
    agent: AuctionAgent,
    tasks: Sequence[AuctionTask],
    config: AuctionConfig | None = None,
    candidate_limit: int | None = None,
) -> list[BundleBid]:
    """Generate profitable feasible bundle bids for one agent up to max_bundle_size."""
    cfg = config or AuctionConfig()
    if not agent.alive or not tasks:
        return []
    eligible = [
        t for t in tasks
        if t.required_capability is None or t.required_capability in agent.capabilities
    ]
    if candidate_limit is not None and not math.isfinite(candidate_limit):
        raise ValueError("candidate_limit must be finite")
    if candidate_limit is not None and candidate_limit > 0 and len(eligible) > candidate_limit:
        eligible.sort(key=lambda t: (agent.position.distance_to(t.position), t.task_id))
        eligible = eligible[:candidate_limit]
    bids: list[BundleBid] = []
    max_k = min(cfg.max_bundle_size, len(eligible))
    for size in range(1, max_k + 1):
        for combo in combinations(eligible, size):
            bid = evaluate_bundle(agent, combo, cfg)
            if bid is not None and bid.net_value > 0.0:
                bids.append(bid)
    bids.sort(key=lambda b: (-b.net_value, -len(b.task_ids), b.task_ids))
    return bids


def generate_all_bids(
    agents: Sequence[AuctionAgent],
    tasks: Sequence[AuctionTask],
    config: AuctionConfig | None = None,
    candidate_limit: int | None = None,
) -> list[BundleBid]:
    """Generate and rank profitable bundle bids across all agents."""
    cfg = config or AuctionConfig()
    bids: list[BundleBid] = []
    for agent in agents:
        bids.extend(generate_agent_bids(agent, tasks, cfg, candidate_limit))
    bids.sort(key=lambda b: (-b.net_value, -len(b.task_ids), b.agent_id, b.task_ids))
    return bids


def _build_auction_result(
    winning_bids: Sequence[BundleBid],
    all_task_ids: Sequence[str],
) -> AuctionResult:
    ordered_winners = tuple(sorted(winning_bids, key=lambda b: b.agent_id))
    assignments = {bid.agent_id: bid.task_ids for bid in ordered_winners}
    task_owners = {tid: bid.agent_id for bid in ordered_winners for tid in bid.task_ids}
    unassigned = tuple(tid for tid in all_task_ids if tid not in task_owners)
    return AuctionResult(
        winning_bids=ordered_winners,
        assignments=assignments,
        task_owners=task_owners,
        unassigned_tasks=unassigned,
        total_net_value=sum(bid.net_value for bid in ordered_winners),
        total_cost=sum(bid.total_cost for bid in ordered_winners),
        total_reward=sum(bid.total_reward for bid in ordered_winners),
    )


def resolve_bundle_bids(
    bids: Sequence[BundleBid],
    task_ids: Sequence[str] = (),
) -> AuctionResult:
    """Select conflict-free winning bundle bids by descending net value."""
    ranked = sorted(
        (b for b in bids if b.net_value > 0.0 and b.task_ids),
        key=lambda b: (-b.net_value, -len(b.task_ids), b.agent_id, b.task_ids),
    )
    used_agents: set[str] = set()
    used_tasks: set[str] = set()
    winners: list[BundleBid] = []
    for bid in ranked:
        if bid.agent_id in used_agents or any(tid in used_tasks for tid in bid.task_ids):
            continue
        used_agents.add(bid.agent_id)
        used_tasks.update(bid.task_ids)
        winners.append(bid)
    universe = tuple(task_ids) if task_ids else tuple(sorted({tid for b in bids for tid in b.task_ids}))
    return _build_auction_result(winners, universe)


def solve_marginal_auction(
    agents: Sequence[AuctionAgent],
    tasks: Sequence[AuctionTask],
    config: AuctionConfig | None = None,
) -> AuctionResult:
    """Allocate tasks iteratively to maximize marginal bundle net value."""
    cfg = config or AuctionConfig()
    if not math.isfinite(cfg.max_bundle_size):
        raise ValueError("max_bundle_size must be finite")
    active_agents = {a.agent_id: a for a in agents if a.alive}
    bundles: dict[str, list[AuctionTask]] = {aid: [] for aid in active_agents}
    current_bids: dict[str, BundleBid | None] = {aid: None for aid in active_agents}
    remaining = {t.task_id: t for t in tasks}
    while remaining:
        best_choice: tuple[float, float, str, str, BundleBid] | None = None
        for aid, agent in active_agents.items():
            if len(bundles[aid]) >= cfg.max_bundle_size:
                continue
            current = current_bids[aid]
            base_val = 0.0 if current is None else current.net_value
            for tid, task in remaining.items():
                bid = evaluate_bundle(agent, [*bundles[aid], task], cfg)
                if bid is None:
                    continue
                marginal = bid.net_value - base_val
                if marginal <= 0.0:
                    continue
                if best_choice is None or (marginal, bid.net_value) > (best_choice[0], best_choice[1]) or (
                    (marginal, bid.net_value) == (best_choice[0], best_choice[1]) and (aid, tid) < (best_choice[2], best_choice[3])
                ):
                    best_choice = (marginal, bid.net_value, aid, tid, bid)
        if best_choice is None:
            break
        _, _, win_aid, win_tid, win_bid = best_choice
        bundles[win_aid].append(remaining.pop(win_tid))
        current_bids[win_aid] = win_bid
    winners = [b for b in current_bids.values() if b is not None]
    return _build_auction_result(winners, [t.task_id for t in tasks])


def run_combinatorial_auction(
    agents: Sequence[AuctionAgent],
    tasks: Sequence[AuctionTask],
    config: AuctionConfig | None = None,
    strategy: str = "marginal",
    candidate_limit: int | None = None,
) -> AuctionResult:
    """Run combinatorial bundle auction using marginal or greedy_bundles WDP."""
    if strategy == "marginal":
        return solve_marginal_auction(agents, tasks, config)
    if strategy == "greedy_bundles":
        bids = generate_all_bids(agents, tasks, config, candidate_limit)
        return resolve_bundle_bids(bids, [t.task_id for t in tasks])
    raise ValueError(f"unsupported auction strategy: {strategy!r}")
