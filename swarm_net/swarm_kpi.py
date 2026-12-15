"""Real-time mission KPI aggregation and SLA scoring for drone swarms."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
import math


class SlaTier(str, Enum):
    """Mission SLA compliance tier derived from 0-100 SLA score."""

    PLATINUM = "platinum"
    GOLD = "gold"
    SILVER = "silver"
    BRONZE = "bronze"
    BREACH = "breach"


def _require_finite(name: str, value: float) -> None:
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")


def _require_unit(name: str, value: float) -> None:
    _require_finite(name, value)
    if not (0.0 <= value <= 1.0):
        raise ValueError(f"{name} must be in [0.0, 1.0]")


@dataclass(frozen=True)
class KpiWeights:
    """Relative weights assigned to each mission KPI dimension."""

    packet_loss: float = 0.25
    energy_efficiency: float = 0.20
    formation_error: float = 0.25
    completion_rate: float = 0.30

    def __post_init__(self) -> None:
        fields = (
            ("packet_loss", self.packet_loss),
            ("energy_efficiency", self.energy_efficiency),
            ("formation_error", self.formation_error),
            ("completion_rate", self.completion_rate),
        )
        for name, val in fields:
            _require_finite(name, val)
            if val < 0.0:
                raise ValueError(f"{name} weight must be >= 0")
        if sum(val for _, val in fields) <= 0.0:
            raise ValueError("sum of KPI weights must be > 0")

    def normalized(self) -> tuple[float, float, float, float]:
        """Return weights scaled so their sum equals 1.0."""
        raw = (
            self.packet_loss,
            self.energy_efficiency,
            self.formation_error,
            self.completion_rate,
        )
        peak = max(raw)
        loss = raw[0] / peak
        energy = raw[1] / peak
        form = raw[2] / peak
        comp = raw[3] / peak
        total = loss + energy + form + comp
        return (loss / total, energy / total, form / total, comp / total)


@dataclass(frozen=True)
class SlaPolicy:
    """Thresholds, window, weights, and snapshot retention for SLA evaluation.

    history_limit is the maximum number of evaluation snapshots kept in order.
    None retains every snapshot. Callers that need a complete series leave the
    limit unset or store each snapshot returned by evaluate themselves.
    """

    max_packet_loss_rate: float = 0.20
    min_energy_efficiency: float = 0.40
    target_energy_efficiency: float = 0.95
    max_formation_error_m: float = 5.0
    min_completion_rate: float = 0.50
    target_completion_rate: float = 1.0
    window_s: float | None = 60.0
    tier_cutoffs: tuple[float, float, float, float] = (95.0, 85.0, 70.0, 50.0)
    weights: KpiWeights = field(default_factory=KpiWeights)
    history_limit: int | None = None

    def __post_init__(self) -> None:
        _require_unit("max_packet_loss_rate", self.max_packet_loss_rate)
        if self.max_packet_loss_rate <= 0.0:
            raise ValueError("max_packet_loss_rate must be > 0")
        _require_unit("min_energy_efficiency", self.min_energy_efficiency)
        _require_unit("target_energy_efficiency", self.target_energy_efficiency)
        if self.target_energy_efficiency <= self.min_energy_efficiency:
            raise ValueError("target_energy_efficiency must exceed minimum")
        _require_finite("max_formation_error_m", self.max_formation_error_m)
        if self.max_formation_error_m <= 0.0:
            raise ValueError("max_formation_error_m must be > 0")
        _require_unit("min_completion_rate", self.min_completion_rate)
        _require_unit("target_completion_rate", self.target_completion_rate)
        if self.target_completion_rate <= self.min_completion_rate:
            raise ValueError("target_completion_rate must exceed minimum")
        if self.window_s is not None:
            _require_finite("window_s", self.window_s)
            if self.window_s <= 0.0:
                raise ValueError("window_s must be > 0")
        p, g, s, b = self.tier_cutoffs
        if not (100.0 >= p > g > s > b >= 0.0):
            raise ValueError("tier_cutoffs must strictly descend in [0, 100]")
        limit = self.history_limit
        if isinstance(limit, bool) or (limit is not None and (not isinstance(limit, int) or limit < 1)):
            raise ValueError("history_limit must be a positive integer or None")


@dataclass(frozen=True)
class KpiSample:
    """Single node telemetry observation for mission KPI aggregation."""

    timestamp_s: float
    node_id: str
    packet_loss_rate: float
    energy_efficiency: float
    formation_error_m: float
    completion_rate: float
    weight: float = 1.0

    def __post_init__(self) -> None:
        if not self.node_id or not self.node_id.strip():
            raise ValueError("node_id must be non-empty")
        _require_finite("timestamp_s", self.timestamp_s)
        _require_unit("packet_loss_rate", self.packet_loss_rate)
        _require_unit("energy_efficiency", self.energy_efficiency)
        _require_finite("formation_error_m", self.formation_error_m)
        if self.formation_error_m < 0.0:
            raise ValueError("formation_error_m must be >= 0")
        _require_unit("completion_rate", self.completion_rate)
        _require_finite("weight", self.weight)
        if self.weight <= 0.0:
            raise ValueError("weight must be > 0")

    @classmethod
    def from_counts(
        cls,
        timestamp_s: float,
        node_id: str,
        packets_sent: int,
        packets_lost: int,
        useful_energy_wh: float,
        consumed_energy_wh: float,
        formation_error_m: float,
        tasks_completed: int,
        tasks_total: int,
        weight: float = 1.0,
    ) -> KpiSample:
        """Build a normalized KpiSample from raw packet, energy, and task counters."""
        if packets_sent < 0 or packets_lost < 0 or packets_lost > packets_sent:
            raise ValueError("invalid packet counts")
        if tasks_total < 0 or tasks_completed < 0 or tasks_completed > tasks_total:
            raise ValueError("invalid task counts")
        _require_finite("useful_energy_wh", useful_energy_wh)
        _require_finite("consumed_energy_wh", consumed_energy_wh)
        if useful_energy_wh < 0.0 or consumed_energy_wh < 0.0:
            raise ValueError("energy values must be >= 0")
        loss = (packets_lost / packets_sent) if packets_sent > 0 else 0.0
        if consumed_energy_wh == 0.0:
            if useful_energy_wh > 0.0:
                raise ValueError("consumed_energy_wh cannot be 0 when useful_energy_wh > 0")
            efficiency = 1.0
        else:
            efficiency = min(1.0, useful_energy_wh / consumed_energy_wh)
        completion = (tasks_completed / tasks_total) if tasks_total > 0 else 1.0
        return cls(timestamp_s, node_id, loss, efficiency, formation_error_m, completion, weight)


@dataclass(frozen=True)
class KpiScoreBreakdown:
    """Normalized 0-100 component scores for each KPI dimension."""

    packet_loss: float
    energy_efficiency: float
    formation_error: float
    completion_rate: float


@dataclass(frozen=True)
class NodeKpiSummary:
    """Per-node aggregated KPI metrics and SLA score inside a window."""

    node_id: str
    sample_count: int
    mean_packet_loss_rate: float
    mean_energy_efficiency: float
    mean_formation_error_m: float
    mean_completion_rate: float
    sla_score: float
    tier: SlaTier
    history_complete: bool = True


@dataclass(frozen=True)
class MissionSlaSnapshot:
    """Aggregated fleet SLA report across the active evaluation window."""

    timestamp_s: float
    window_start_s: float
    window_end_s: float
    sample_count: int
    active_nodes: int
    mean_packet_loss_rate: float
    mean_energy_efficiency: float
    mean_formation_error_m: float
    mean_completion_rate: float
    scores: KpiScoreBreakdown
    sla_score: float
    tier: SlaTier
    breaches: tuple[str, ...]
    sla_met: bool
    history_complete: bool = True


def _clamp_score(value: float) -> float:
    return max(0.0, min(100.0, value))


def score_lower_is_better(value: float, max_tolerable: float) -> float:
    """Normalize a lower-is-better metric into [0.0, 100.0]."""
    _require_finite("value", value)
    _require_finite("max_tolerable", max_tolerable)
    if value <= 0.0:
        return 100.0
    if value >= max_tolerable:
        return 0.0
    return _clamp_score(100.0 * (1.0 - value / max_tolerable))


def score_higher_is_better(value: float, floor: float, target: float) -> float:
    """Normalize a higher-is-better metric from [floor, target] into [0.0, 100.0]."""
    _require_finite("value", value)
    _require_finite("floor", floor)
    _require_finite("target", target)
    if value <= floor:
        return 0.0
    if value >= target:
        return 100.0
    return _clamp_score(100.0 * (value - floor) / (target - floor))


def compute_score_breakdown(
    packet_loss_rate: float,
    energy_efficiency: float,
    formation_error_m: float,
    completion_rate: float,
    policy: SlaPolicy,
) -> KpiScoreBreakdown:
    """Compute normalized 0-100 component scores under the given SLA policy."""
    _require_unit("packet_loss_rate", packet_loss_rate)
    _require_unit("energy_efficiency", energy_efficiency)
    _require_finite("formation_error_m", formation_error_m)
    if formation_error_m < 0.0:
        raise ValueError("formation_error_m must be >= 0")
    _require_unit("completion_rate", completion_rate)
    return KpiScoreBreakdown(
        packet_loss=score_lower_is_better(packet_loss_rate, policy.max_packet_loss_rate),
        energy_efficiency=score_higher_is_better(
            energy_efficiency, policy.min_energy_efficiency, policy.target_energy_efficiency
        ),
        formation_error=score_lower_is_better(formation_error_m, policy.max_formation_error_m),
        completion_rate=score_higher_is_better(
            completion_rate, policy.min_completion_rate, policy.target_completion_rate
        ),
    )


def compute_weighted_sla_score(breakdown: KpiScoreBreakdown, weights: KpiWeights) -> float:
    """Combine KPI component scores into a single 0-100 SLA score."""
    _require_finite("packet_loss", breakdown.packet_loss)
    _require_finite("energy_efficiency", breakdown.energy_efficiency)
    _require_finite("formation_error", breakdown.formation_error)
    _require_finite("completion_rate", breakdown.completion_rate)
    w_loss, w_energy, w_form, w_comp = weights.normalized()
    total = (
        breakdown.packet_loss * w_loss
        + breakdown.energy_efficiency * w_energy
        + breakdown.formation_error * w_form
        + breakdown.completion_rate * w_comp
    )
    _require_finite("sla score", total)
    return _clamp_score(total)


def classify_sla_tier(score: float, policy: SlaPolicy) -> SlaTier:
    """Map a 0-100 SLA score onto a compliance tier."""
    _require_finite("score", score)
    platinum, gold, silver, bronze = policy.tier_cutoffs
    if score >= platinum:
        return SlaTier.PLATINUM
    if score >= gold:
        return SlaTier.GOLD
    if score >= silver:
        return SlaTier.SILVER
    if score >= bronze:
        return SlaTier.BRONZE
    return SlaTier.BREACH


def detect_sla_breaches(
    packet_loss_rate: float,
    energy_efficiency: float,
    formation_error_m: float,
    completion_rate: float,
    policy: SlaPolicy,
) -> tuple[str, ...]:
    """Return breach identifiers in policy order: packet_loss_exceeded, energy_efficiency_below_floor, formation_error_exceeded, completion_rate_below_floor."""
    _require_unit("packet_loss_rate", packet_loss_rate)
    _require_unit("energy_efficiency", energy_efficiency)
    _require_finite("formation_error_m", formation_error_m)
    if formation_error_m < 0.0:
        raise ValueError("formation_error_m must be >= 0")
    _require_unit("completion_rate", completion_rate)
    breaches: list[str] = []
    if packet_loss_rate > policy.max_packet_loss_rate:
        breaches.append("packet_loss_exceeded")
    if energy_efficiency < policy.min_energy_efficiency:
        breaches.append("energy_efficiency_below_floor")
    if formation_error_m > policy.max_formation_error_m:
        breaches.append("formation_error_exceeded")
    if completion_rate < policy.min_completion_rate:
        breaches.append("completion_rate_below_floor")
    return tuple(breaches)


def _weighted_means(samples: list[KpiSample]) -> tuple[float, float, float, float]:
    peak = max(s.weight for s in samples)
    scaled = [s.weight / peak for s in samples]
    total_w = sum(scaled)
    pairs = zip(samples, scaled, strict=True)
    loss = sum(s.packet_loss_rate * w for s, w in pairs) / total_w
    losses = [s.packet_loss_rate for s in samples]
    if min(losses) == max(losses):
        loss = min(losses)
    pairs = zip(samples, scaled, strict=True)
    energy = sum(s.energy_efficiency * w for s, w in pairs) / total_w
    energies = [s.energy_efficiency for s in samples]
    if min(energies) == max(energies):
        energy = min(energies)
    pairs = zip(samples, scaled, strict=True)
    form = sum(s.formation_error_m * w for s, w in pairs) / total_w
    forms = [s.formation_error_m for s in samples]
    if min(forms) == max(forms):
        form = min(forms)
    if not math.isfinite(form):
        largest = max(s.formation_error_m for s in samples)
        scaled_sum = sum(
            (s.formation_error_m / largest) * w
            for s, w in zip(samples, scaled, strict=True)
        )
        form = (scaled_sum / total_w) * largest
    pairs = zip(samples, scaled, strict=True)
    comp = sum(s.completion_rate * w for s, w in pairs) / total_w
    comps = [s.completion_rate for s in samples]
    if min(comps) == max(comps):
        comp = min(comps)
    return (loss, energy, form, comp)


class SwarmKpiAggregator:
    """Sliding-window mission KPI aggregator and real-time SLA evaluator."""

    def __init__(self, policy: SlaPolicy | None = None) -> None:
        self._policy = policy if policy is not None else SlaPolicy()
        self._samples: list[KpiSample] = []
        self._history: list[MissionSlaSnapshot] = []
        self._latest_ts: float | None = None
        self._retained_from_s: float | None = None
        self._first_discarded_s: float | None = None

    @property
    def policy(self) -> SlaPolicy:
        return self._policy

    @property
    def sample_count(self) -> int:
        return len(self._samples)

    @property
    def history(self) -> tuple[MissionSlaSnapshot, ...]:
        return tuple(self._history)

    def record(self, sample: KpiSample) -> None:
        """Ingest one KPI sample and prune expired entries outside the window."""
        self._samples.append(sample)
        if self._latest_ts is None or sample.timestamp_s > self._latest_ts:
            self._latest_ts = sample.timestamp_s
        if self._policy.window_s is not None:
            self.prune(self._latest_ts - self._policy.window_s)

    def record_many(self, samples: tuple[KpiSample, ...] | list[KpiSample]) -> None:
        """Ingest a batch of KPI samples."""
        for sample in samples:
            self.record(sample)

    def prune(self, min_timestamp_s: float) -> int:
        """Remove samples strictly older than min_timestamp_s and return removed count."""
        _require_finite("min_timestamp_s", min_timestamp_s)
        kept = [s for s in self._samples if s.timestamp_s >= min_timestamp_s]
        removed = len(self._samples) - len(kept)
        if removed and (self._retained_from_s is None or min_timestamp_s > self._retained_from_s):
            self._retained_from_s = min_timestamp_s
        if removed and self._policy.window_s is None:
            earliest = min(s.timestamp_s for s in self._samples)
            if self._first_discarded_s is None or earliest < self._first_discarded_s:
                self._first_discarded_s = earliest
        self._samples = kept
        return removed

    def reset(self) -> None:
        """Clear all retained samples and evaluation history."""
        self._samples.clear()
        self._history.clear()
        self._latest_ts = None
        self._retained_from_s = None
        self._first_discarded_s = None

    def _active_window(self, timestamp_s: float | None) -> tuple[float, float, list[KpiSample]]:
        ref = timestamp_s if timestamp_s is not None else self._latest_ts
        if ref is None:
            raise ValueError("cannot evaluate SLA without samples or explicit timestamp")
        _require_finite("timestamp_s", ref)
        if self._policy.window_s is None:
            eligible = [s for s in self._samples if s.timestamp_s <= ref]
            start = min((s.timestamp_s for s in eligible), default=ref)
            return (start, ref, eligible)
        start = ref - self._policy.window_s
        return (start, ref, [s for s in self._samples if start <= s.timestamp_s <= ref])

    def _retain(self, snap: MissionSlaSnapshot) -> None:
        """Append one snapshot, dropping the oldest past history_limit."""
        self._history.append(snap)
        limit = self._policy.history_limit
        if limit is not None and len(self._history) > limit:
            del self._history[:-limit]

    def _history_complete(self, start: float, end: float) -> bool:
        if self._policy.window_s is None:
            return self._first_discarded_s is None or end < self._first_discarded_s
        boundary = self._retained_from_s
        return boundary is None or start >= boundary

    def evaluate(self, timestamp_s: float | None = None) -> MissionSlaSnapshot:
        """Compute an SLA snapshot across the active window and append to history."""
        start, end, active = self._active_window(timestamp_s)
        complete = self._history_complete(start, end)
        breaches: tuple[str, ...]
        if not active:
            breaches = ("no_active_samples",) if complete else ("insufficient_history",)
            snap = MissionSlaSnapshot(
                end, start, end, 0, 0, 0.0, 0.0, 0.0, 0.0,
                KpiScoreBreakdown(0.0, 0.0, 0.0, 0.0),
                0.0, SlaTier.BREACH, breaches, False, complete,
            )
            self._retain(snap)
            return snap
        loss, energy, form, comp = _weighted_means(active)
        breakdown = compute_score_breakdown(loss, energy, form, comp, self._policy)
        sla = compute_weighted_sla_score(breakdown, self._policy.weights)
        tier = classify_sla_tier(sla, self._policy)
        metric_breaches = detect_sla_breaches(loss, energy, form, comp, self._policy)
        breaches = metric_breaches if complete else ("insufficient_history",) + metric_breaches
        nodes = len({s.node_id for s in active})
        snap = MissionSlaSnapshot(
            end, start, end, len(active), nodes,
            loss, energy, form, comp,
            breakdown, sla, tier, breaches,
            complete and tier != SlaTier.BREACH and not metric_breaches,
            complete,
        )
        self._retain(snap)
        return snap

    def node_breakdown(self, timestamp_s: float | None = None) -> dict[str, NodeKpiSummary]:
        """Return per-node KPI summaries and SLA tiers inside the active window."""
        start, end, active = self._active_window(timestamp_s)
        complete = self._history_complete(start, end)
        grouped: dict[str, list[KpiSample]] = {}
        for sample in active:
            grouped.setdefault(sample.node_id, []).append(sample)
        result: dict[str, NodeKpiSummary] = {}
        for node_id in sorted(grouped):
            samples = grouped[node_id]
            loss, energy, form, comp = _weighted_means(samples)
            breakdown = compute_score_breakdown(loss, energy, form, comp, self._policy)
            sla = compute_weighted_sla_score(breakdown, self._policy.weights)
            result[node_id] = NodeKpiSummary(
                node_id=node_id,
                sample_count=len(samples),
                mean_packet_loss_rate=loss,
                mean_energy_efficiency=energy,
                mean_formation_error_m=form,
                mean_completion_rate=comp,
                sla_score=sla,
                tier=classify_sla_tier(sla, self._policy),
                history_complete=complete,
            )
        return result

    def trend_delta(self) -> float | None:
        """Return SLA score change between the last two evaluations, or None."""
        if len(self._history) < 2:
            return None
        return self._history[-1].sla_score - self._history[-2].sla_score
