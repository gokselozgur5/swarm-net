"""Multi-subsystem heartbeat and deadman watchdog with escalated recovery."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
import math


class SubsystemHealth(str, Enum):
    """Operational health tier for a monitored subsystem."""

    HEALTHY = "healthy"
    DEGRADED = "degraded"
    TIMED_OUT = "timed_out"
    DEAD = "dead"


class RecoveryAction(str, Enum):
    """Ordered failsafe and recovery actions triggered on watchdog escalation."""

    NONE = "none"
    WARN = "warn"
    RESTART_SUBSYSTEM = "restart_subsystem"
    FAILSAFE_HOLD = "failsafe_hold"
    RTL = "rtl"
    EMERGENCY_LAND = "emergency_land"
    KILL_SWITCH = "kill_switch"


@dataclass(frozen=True)
class SubsystemPolicy:
    """Timeout, deadman, escalation, and hysteresis policy for a subsystem."""

    name: str
    timeout_s: float
    deadman_timeout_s: float | None = None
    warning_ratio: float = 0.7
    escalation_ladder: tuple[RecoveryAction, ...] = (
        RecoveryAction.WARN,
        RecoveryAction.RESTART_SUBSYSTEM,
        RecoveryAction.FAILSAFE_HOLD,
        RecoveryAction.RTL,
    )
    escalation_interval_s: float = 2.0
    recover_streak: int = 2
    critical: bool = True

    def __post_init__(self) -> None:
        if not self.name or not self.name.strip():
            raise ValueError("subsystem name must be non-empty")
        if not math.isfinite(self.timeout_s) or self.timeout_s <= 0.0:
            raise ValueError("timeout_s must be finite and > 0")
        deadman = self.deadman_timeout_s
        if deadman is not None and (not math.isfinite(deadman) or deadman < self.timeout_s):
            raise ValueError("deadman_timeout_s must be finite and >= timeout_s")
        if not math.isfinite(self.warning_ratio) or not (0.0 < self.warning_ratio <= 1.0):
            raise ValueError("warning_ratio must be in (0.0, 1.0]")
        if not math.isfinite(self.escalation_interval_s) or self.escalation_interval_s < 0.0:
            raise ValueError("escalation_interval_s must be finite and >= 0")
        if not math.isfinite(self.recover_streak):
            raise ValueError("recover_streak must be finite")
        if self.recover_streak < 1:
            raise ValueError("recover_streak must be >= 1")
        if not self.escalation_ladder:
            raise ValueError("escalation_ladder must be non-empty")

    @property
    def effective_deadman_s(self) -> float:
        """Return explicit deadman timeout or default 2x heartbeat timeout."""
        return self.deadman_timeout_s if self.deadman_timeout_s is not None else self.timeout_s * 2.0


@dataclass(frozen=True)
class WatchdogEvent:
    """Immutable audit record emitted on health transition or escalation."""

    node_id: str
    subsystem: str
    timestamp_s: float
    previous_health: SubsystemHealth
    new_health: SubsystemHealth
    action: RecoveryAction
    escalation_level: int
    reason: str


@dataclass(frozen=True)
class SubsystemSnapshot:
    """Point-in-time state snapshot for a node subsystem."""

    node_id: str
    subsystem: str
    health: SubsystemHealth
    last_heartbeat_s: float
    age_s: float
    escalation_level: int
    current_action: RecoveryAction
    timeout_count: int
    recovery_count: int
    clean_streak: int
    deadman_tripped: bool


@dataclass(frozen=True)
class FleetHealthSummary:
    """Aggregated fleet-wide health counts, worst action, and alert lists."""

    timestamp_s: float
    total_nodes: int
    total_subsystems: int
    healthy_count: int
    degraded_count: int
    timed_out_count: int
    dead_count: int
    highest_action: RecoveryAction
    unhealthy_nodes: tuple[str, ...]
    dead_nodes: tuple[str, ...]
    critical_alerts: tuple[str, ...]


_ACTION_SEVERITY: dict[RecoveryAction, int] = {
    RecoveryAction.NONE: 0,
    RecoveryAction.WARN: 1,
    RecoveryAction.RESTART_SUBSYSTEM: 2,
    RecoveryAction.FAILSAFE_HOLD: 3,
    RecoveryAction.RTL: 4,
    RecoveryAction.EMERGENCY_LAND: 5,
    RecoveryAction.KILL_SWITCH: 6,
}


def _require_id(value: str, label: str) -> str:
    if not value or not value.strip():
        raise ValueError(f"{label} must be non-empty")
    return value


def _require_ts(timestamp_s: float) -> float:
    if not math.isfinite(timestamp_s):
        raise ValueError("timestamp_s must be finite")
    return timestamp_s


@dataclass
class _SubsystemRecord:
    """Mutable per-node subsystem watchdog tracking record."""

    policy: SubsystemPolicy
    last_heartbeat_s: float
    health: SubsystemHealth = SubsystemHealth.HEALTHY
    escalation_level: int = 0
    current_action: RecoveryAction = RecoveryAction.NONE
    last_escalation_s: float | None = None
    timeout_count: int = 0
    recovery_count: int = 0
    clean_streak: int = 0
    deadman_tripped: bool = False
    committed_s: float = 0.0

    def to_snapshot(self, node_id: str, now_s: float) -> SubsystemSnapshot:
        """Build an immutable snapshot at now_s."""
        return SubsystemSnapshot(
            node_id=node_id,
            subsystem=self.policy.name,
            health=self.health,
            last_heartbeat_s=self.last_heartbeat_s,
            age_s=max(0.0, now_s - self.last_heartbeat_s),
            escalation_level=self.escalation_level,
            current_action=self.current_action,
            timeout_count=self.timeout_count,
            recovery_count=self.recovery_count,
            clean_streak=self.clean_streak,
            deadman_tripped=self.deadman_tripped,
        )


class SwarmWatchdog:
    """Multi-node, multi-subsystem heartbeat and deadman watchdog.

    history_limit bounds retained transition events. None keeps the full
    ordered history. Unregistering a node drops that node's events.
    """

    def __init__(
        self,
        default_policies: tuple[SubsystemPolicy, ...] = (),
        history_limit: int | None = None,
    ) -> None:
        if history_limit is not None and not math.isfinite(history_limit):
            raise ValueError("history_limit must be finite")
        if history_limit is not None and history_limit < 1:
            raise ValueError("history_limit must be >= 1")
        self._default_policies: tuple[SubsystemPolicy, ...] = default_policies
        self._history_limit = history_limit
        self._nodes: dict[str, dict[str, _SubsystemRecord]] = {}
        self._events: list[WatchdogEvent] = []
        self._latest_timestamp_s: float = 0.0

    def register_node(
        self,
        node_id: str,
        timestamp_s: float = 0.0,
        policies: tuple[SubsystemPolicy, ...] | None = None,
    ) -> None:
        """Register a node and attach default or custom subsystem policies."""
        _require_id(node_id, "node_id")
        ts = _require_ts(timestamp_s)
        existing = self._nodes.get(node_id, {})
        additions: dict[str, _SubsystemRecord] = {}
        for policy in self._default_policies if policies is None else policies:
            record = additions.get(policy.name) or existing.get(policy.name)
            if record is None:
                additions[policy.name] = _SubsystemRecord(
                    policy=policy, last_heartbeat_s=ts, committed_s=ts,
                )
            elif record.policy != policy:
                raise ValueError(f"subsystem {policy.name!r} is already registered with a different policy")
        self._nodes.setdefault(node_id, {}).update(additions)
        if additions:
            self._latest_timestamp_s = max(self._latest_timestamp_s, ts)

    def register_subsystem(
        self,
        node_id: str,
        policy: SubsystemPolicy,
        timestamp_s: float = 0.0,
    ) -> None:
        """Register one subsystem. An identical policy leaves its record unchanged."""
        self.register_node(node_id, timestamp_s, (policy,))

    def unregister_node(self, node_id: str) -> bool:
        """Remove a node, its subsystem records, and its retained events."""
        removed = self._nodes.pop(node_id, None) is not None
        if removed:
            self._events = [event for event in self._events if event.node_id != node_id]
        return removed

    def _get_record(self, node_id: str, subsystem: str) -> _SubsystemRecord:
        subs = self._nodes.get(node_id)
        if subs is None:
            raise KeyError(f"Unknown node: {node_id}")
        rec = subs.get(subsystem)
        if rec is None:
            raise KeyError(f"Unknown subsystem {subsystem!r} for node {node_id!r}")
        return rec

    def _emit_event(
        self,
        node_id: str,
        rec: _SubsystemRecord,
        timestamp_s: float,
        previous_health: SubsystemHealth,
        reason: str,
    ) -> WatchdogEvent:
        event = WatchdogEvent(
            node_id=node_id,
            subsystem=rec.policy.name,
            timestamp_s=timestamp_s,
            previous_health=previous_health,
            new_health=rec.health,
            action=rec.current_action,
            escalation_level=rec.escalation_level,
            reason=reason,
        )
        self._events.append(event)
        limit = self._history_limit
        if limit is not None and len(self._events) > limit:
            del self._events[:-limit]
        return event

    def _recover_record(
        self,
        node_id: str,
        rec: _SubsystemRecord,
        ts: float,
        prev: SubsystemHealth,
    ) -> None:
        rec.clean_streak += 1
        if rec.clean_streak < rec.policy.recover_streak:
            return
        rec.health = SubsystemHealth.HEALTHY
        rec.escalation_level = 0
        rec.current_action = RecoveryAction.NONE
        rec.last_escalation_s = None
        rec.deadman_tripped = False
        rec.clean_streak = 0
        rec.recovery_count += 1
        self._emit_event(node_id, rec, ts, prev, "recovered")

    @staticmethod
    def _ladder_action(policy: SubsystemPolicy, level: int) -> RecoveryAction:
        if level <= 0:
            return RecoveryAction.NONE
        idx = min(level - 1, len(policy.escalation_ladder) - 1)
        return policy.escalation_ladder[idx]

    def heartbeat(
        self,
        node_id: str,
        subsystem: str,
        timestamp_s: float,
        degraded: bool = False,
    ) -> SubsystemSnapshot:
        """Record a monotonic subsystem heartbeat and apply recovery hysteresis."""
        ts = _require_ts(timestamp_s)
        rec = self._get_record(node_id, subsystem)
        if ts < rec.last_heartbeat_s:
            raise ValueError("heartbeat timestamp must be monotonic")
        if ts - rec.last_heartbeat_s >= rec.policy.timeout_s:
            rec.clean_streak = 0
        prev = rec.health
        rec.last_heartbeat_s = ts
        rec.committed_s = ts
        self._latest_timestamp_s = max(self._latest_timestamp_s, ts)
        if degraded:
            rec.clean_streak = 0
            rec.health = SubsystemHealth.DEGRADED
            rec.escalation_level = max(1, rec.escalation_level)
            rec.current_action = self._ladder_action(rec.policy, rec.escalation_level)
            if prev != SubsystemHealth.DEGRADED:
                self._emit_event(node_id, rec, ts, prev, "degraded_heartbeat")
        elif prev != SubsystemHealth.HEALTHY or rec.escalation_level > 0:
            self._recover_record(node_id, rec, ts, prev)
        return rec.to_snapshot(node_id, ts)

    def _escalate_record(
        self, node_id: str, rec: _SubsystemRecord, now_s: float,
        new_health: SubsystemHealth, new_level: int, reason: str,
    ) -> WatchdogEvent:
        prev = rec.health
        rec.health = new_health
        rec.clean_streak = 0
        rec.escalation_level = min(len(rec.policy.escalation_ladder), max(1, new_level))
        rec.current_action = self._ladder_action(rec.policy, rec.escalation_level)
        rec.last_escalation_s = now_s
        rec.committed_s = now_s
        return self._emit_event(node_id, rec, now_s, prev, reason)

    def _derive_as_of_state(
        self, rec: _SubsystemRecord, now_s: float,
    ) -> tuple[SubsystemHealth, int, RecoveryAction, bool]:
        age = now_s - rec.last_heartbeat_s
        if age < 0.0:
            return rec.health, rec.escalation_level, rec.current_action, rec.deadman_tripped
        health = rec.health
        esc = rec.escalation_level
        action = rec.current_action
        deadman = rec.deadman_tripped
        max_lvl = len(rec.policy.escalation_ladder)
        due = rec.last_escalation_s is None or (now_s - rec.last_escalation_s) >= rec.policy.escalation_interval_s
        if age >= rec.policy.effective_deadman_s:
            first_deadman = not deadman
            deadman = True
            target = max(2, esc + 1) if first_deadman else (esc + 1 if due else esc)
            target = min(max_lvl, target)
            if first_deadman or target > esc or health != SubsystemHealth.DEAD:
                health = SubsystemHealth.DEAD
                esc = min(max_lvl, max(1, target))
                action = self._ladder_action(rec.policy, esc)
        elif age >= rec.policy.timeout_s:
            if health not in (SubsystemHealth.TIMED_OUT, SubsystemHealth.DEAD):
                health = SubsystemHealth.TIMED_OUT
                esc = min(max_lvl, max(1, esc))
                action = self._ladder_action(rec.policy, esc)
            elif due and esc < max_lvl:
                esc = esc + 1
                health = SubsystemHealth.TIMED_OUT
                action = self._ladder_action(rec.policy, esc)
        elif age >= rec.policy.timeout_s * rec.policy.warning_ratio and health == SubsystemHealth.HEALTHY:
            health = SubsystemHealth.DEGRADED
            esc = min(max_lvl, max(1, 1))
            action = self._ladder_action(rec.policy, esc)
        return health, esc, action, deadman

    def _as_of_snapshot(self, node_id: str, rec: _SubsystemRecord, now_s: float) -> SubsystemSnapshot:
        if now_s < rec.committed_s:
            raise ValueError("history unavailable")
        health, esc, action, deadman = self._derive_as_of_state(rec, now_s)
        snap = rec.to_snapshot(node_id, now_s)
        if (health, esc, action, deadman) == (snap.health, snap.escalation_level, snap.current_action, snap.deadman_tripped):
            return snap
        return SubsystemSnapshot(
            node_id, rec.policy.name, health, rec.last_heartbeat_s, snap.age_s,
            esc, action, rec.timeout_count, rec.recovery_count, rec.clean_streak, deadman,
        )

    def _evaluate_record(self, node_id: str, rec: _SubsystemRecord, now_s: float) -> WatchdogEvent | None:
        age = now_s - rec.last_heartbeat_s
        if age < 0.0:
            return None
        if age >= rec.policy.timeout_s and rec.clean_streak:
            rec.clean_streak = 0
            rec.committed_s = now_s
        max_lvl = len(rec.policy.escalation_ladder)
        due = rec.last_escalation_s is None or (now_s - rec.last_escalation_s) >= rec.policy.escalation_interval_s
        if age >= rec.policy.effective_deadman_s:
            first_deadman = not rec.deadman_tripped
            rec.deadman_tripped = True
            if rec.health not in (SubsystemHealth.TIMED_OUT, SubsystemHealth.DEAD):
                rec.timeout_count += 1
            target = max(2, rec.escalation_level + 1) if first_deadman else (rec.escalation_level + 1 if due else rec.escalation_level)
            target = min(max_lvl, target)
            if first_deadman or target > rec.escalation_level or rec.health != SubsystemHealth.DEAD:
                return self._escalate_record(node_id, rec, now_s, SubsystemHealth.DEAD, target, "deadman_timeout")
        elif age >= rec.policy.timeout_s:
            if rec.health not in (SubsystemHealth.TIMED_OUT, SubsystemHealth.DEAD):
                rec.timeout_count += 1
                return self._escalate_record(node_id, rec, now_s, SubsystemHealth.TIMED_OUT, max(1, rec.escalation_level), "heartbeat_timeout")
            if due and rec.escalation_level < max_lvl:
                return self._escalate_record(node_id, rec, now_s, SubsystemHealth.TIMED_OUT, rec.escalation_level + 1, "heartbeat_timeout")
        elif age >= rec.policy.timeout_s * rec.policy.warning_ratio and rec.health == SubsystemHealth.HEALTHY:
            return self._escalate_record(node_id, rec, now_s, SubsystemHealth.DEGRADED, 1, "heartbeat_warning")
        return None

    def evaluate(self, timestamp_s: float) -> list[WatchdogEvent]:
        """Evaluate all registered subsystems at timestamp_s and return emitted events."""
        now_s = _require_ts(timestamp_s)
        self._latest_timestamp_s = max(self._latest_timestamp_s, now_s)
        emitted: list[WatchdogEvent] = []
        for node_id in sorted(self._nodes):
            for name in sorted(self._nodes[node_id]):
                event = self._evaluate_record(node_id, self._nodes[node_id][name], now_s)
                if event is not None:
                    emitted.append(event)
        return emitted

    def reset_subsystem(self, node_id: str, subsystem: str, timestamp_s: float) -> SubsystemSnapshot:
        """Manually reset a subsystem to HEALTHY and clear its escalation state."""
        ts = _require_ts(timestamp_s)
        rec = self._get_record(node_id, subsystem)
        prev = rec.health
        rec.last_heartbeat_s = ts
        rec.health = SubsystemHealth.HEALTHY
        rec.escalation_level = 0
        rec.current_action = RecoveryAction.NONE
        rec.last_escalation_s = None
        rec.clean_streak = 0
        rec.deadman_tripped = False
        rec.committed_s = ts
        self._latest_timestamp_s = max(self._latest_timestamp_s, ts)
        self._emit_event(node_id, rec, ts, prev, "manual_reset")
        return rec.to_snapshot(node_id, ts)

    def snapshot(self, node_id: str, subsystem: str, timestamp_s: float | None = None) -> SubsystemSnapshot:
        """Return a snapshot for a single node subsystem."""
        now_s = self._latest_timestamp_s if timestamp_s is None else _require_ts(timestamp_s)
        return self._as_of_snapshot(node_id, self._get_record(node_id, subsystem), now_s)

    def node_health(self, node_id: str, timestamp_s: float | None = None) -> dict[str, SubsystemSnapshot]:
        """Return snapshots for all subsystems on a node."""
        now_s = self._latest_timestamp_s if timestamp_s is None else _require_ts(timestamp_s)
        subs = self._nodes.get(node_id)
        if subs is None:
            raise KeyError(f"Unknown node: {node_id}")
        return {name: self._as_of_snapshot(node_id, subs[name], now_s) for name in sorted(subs)}

    def events(self, node_id: str | None = None) -> tuple[WatchdogEvent, ...]:
        """Return immutable watchdog events, optionally filtered by node_id."""
        if node_id is None:
            return tuple(self._events)
        return tuple(e for e in self._events if e.node_id == node_id)

    def fleet_summary(self, timestamp_s: float | None = None) -> FleetHealthSummary:
        """Compute fleet-wide health counts, worst action, and critical alerts."""
        now_s = self._latest_timestamp_s if timestamp_s is None else _require_ts(timestamp_s)
        counts = {tier: 0 for tier in SubsystemHealth}
        highest = RecoveryAction.NONE
        unhealthy: list[str] = []
        dead: list[str] = []
        alerts: list[str] = []
        total_subs = 0
        for node_id in sorted(self._nodes):
            node_unhealthy = False
            node_dead = False
            for name, rec in sorted(self._nodes[node_id].items()):
                total_subs += 1
                snap = self._as_of_snapshot(node_id, rec, now_s)
                counts[snap.health] += 1
                if _ACTION_SEVERITY[snap.current_action] > _ACTION_SEVERITY[highest]:
                    highest = snap.current_action
                if snap.health != SubsystemHealth.HEALTHY:
                    node_unhealthy = True
                if snap.health == SubsystemHealth.DEAD:
                    node_dead = True
                if rec.policy.critical and snap.health in (SubsystemHealth.TIMED_OUT, SubsystemHealth.DEAD):
                    alerts.append(f"{node_id}:{name}:{snap.health.value}:{snap.current_action.value}")
            if node_unhealthy:
                unhealthy.append(node_id)
            if node_dead:
                dead.append(node_id)
        return FleetHealthSummary(
            timestamp_s=now_s, total_nodes=len(self._nodes), total_subsystems=total_subs,
            healthy_count=counts[SubsystemHealth.HEALTHY], degraded_count=counts[SubsystemHealth.DEGRADED],
            timed_out_count=counts[SubsystemHealth.TIMED_OUT], dead_count=counts[SubsystemHealth.DEAD],
            highest_action=highest, unhealthy_nodes=tuple(unhealthy),
            dead_nodes=tuple(dead), critical_alerts=tuple(alerts),
        )
