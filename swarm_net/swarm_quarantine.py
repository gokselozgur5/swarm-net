"""Byzantine and spoofed node quarantine with trust decay and rehabilitation."""

from __future__ import annotations

from dataclasses import dataclass, replace
from enum import Enum
import math

Point3D = tuple[float, float, float]


class NodeStatus(str, Enum):
    """Operational trust tier of a tracked swarm participant."""

    TRUSTED = "trusted"
    PROBATION = "probation"
    QUARANTINED = "quarantined"


class AnomalyReason(str, Enum):
    """Detected cause of telemetry distrust."""

    INVALID_SIGNATURE = "invalid_signature"
    POSITION_JUMP = "position_jump"
    TIMESTAMP_REPLAY = "timestamp_replay"
    STALE_DECAY = "stale_decay"
    MANUAL_OVERRIDE = "manual_override"


@dataclass(frozen=True)
class QuarantineConfig:
    """Thresholds, penalties, decay, and rehabilitation settings."""

    initial_trust: float = 1.0
    max_speed_mps: float = 45.0
    position_tolerance_m: float = 2.0
    jump_penalty: float = 0.35
    invalid_sig_penalty: float = 0.55
    replay_penalty: float = 0.30
    critical_jump_factor: float = 3.0
    critical_sig_failures: int = 2
    trust_decay_rate_per_s: float = 0.02
    stale_grace_s: float = 5.0
    recovery_step: float = 0.10
    quarantine_threshold: float = 0.35
    probation_threshold: float = 0.70
    rehab_threshold: float = 0.75
    cooldown_s: float = 15.0
    rehab_clean_streak: int = 4

    def __post_init__(self) -> None:
        unit_fields = (
            self.initial_trust,
            self.jump_penalty,
            self.invalid_sig_penalty,
            self.replay_penalty,
            self.recovery_step,
            self.quarantine_threshold,
            self.probation_threshold,
            self.rehab_threshold,
        )
        if not all(math.isfinite(v) and 0.0 <= v <= 1.0 for v in unit_fields):
            raise ValueError("trust, penalty, and threshold values must be in [0.0, 1.0]")
        if self.quarantine_threshold >= self.probation_threshold:
            raise ValueError("quarantine_threshold must be < probation_threshold")
        if self.max_speed_mps <= 0.0 or not math.isfinite(self.max_speed_mps):
            raise ValueError("max_speed_mps must be finite and > 0")
        non_neg = (
            self.position_tolerance_m,
            self.cooldown_s,
            self.trust_decay_rate_per_s,
            self.stale_grace_s,
        )
        if not all(math.isfinite(v) and v >= 0.0 for v in non_neg):
            raise ValueError("tolerance, cooldown, stale_grace_s, and decay rate must be finite and non-negative")
        if self.critical_sig_failures < 1 or self.rehab_clean_streak < 1 or not math.isfinite(self.critical_jump_factor) or self.critical_jump_factor < 1.0:
            raise ValueError("failure counts >= 1 and finite critical_jump_factor >= 1.0 required")


@dataclass(frozen=True)
class TelemetryObservation:
    """Single node position and signature observation at timestamp_s."""

    node_id: str
    timestamp_s: float
    position: Point3D
    signature_valid: bool = True

    def __post_init__(self) -> None:
        if not self.node_id or not self.node_id.strip():
            raise ValueError("node_id must be non-empty")
        if not math.isfinite(self.timestamp_s):
            raise ValueError("timestamp_s must be finite")
        if len(self.position) != 3 or not all(math.isfinite(c) for c in self.position):
            raise ValueError("position must contain 3 finite coordinates")


@dataclass(frozen=True)
class AnomalyAssessment:
    """Scored anomaly evaluation for a single telemetry observation."""

    anomaly_score: float
    penalty: float
    reasons: tuple[AnomalyReason, ...]
    implied_speed_mps: float
    critical: bool


def assess_observation(
    obs: TelemetryObservation,
    prev_obs: TelemetryObservation | None,
    config: QuarantineConfig,
) -> AnomalyAssessment:
    """Evaluate signature validity, timestamp monotonicity, and 3D position jump."""
    if not obs.signature_valid:
        return AnomalyAssessment(
            min(1.0, max(0.60, config.invalid_sig_penalty)),
            min(1.0, config.invalid_sig_penalty),
            (AnomalyReason.INVALID_SIGNATURE,),
            0.0,
            False,
        )
    reasons: list[AnomalyReason] = []
    score, penalty, implied_speed, critical = 0.0, 0.0, 0.0, False
    if prev_obs is not None:
        dt = obs.timestamp_s - prev_obs.timestamp_s
        if dt <= 0.0:
            reasons.append(AnomalyReason.TIMESTAMP_REPLAY)
            score += 0.35
            penalty += config.replay_penalty
        else:
            dist = math.dist(obs.position, prev_obs.position)
            implied_speed = dist / dt
            allowed = config.max_speed_mps * dt + config.position_tolerance_m
            if dist > allowed:
                if allowed < 1.0:
                    raise ValueError("allowed jump must be at least 1")
                excess = (dist - allowed) / max(allowed, 1.0)
                reasons.append(AnomalyReason.POSITION_JUMP)
                score += min(1.0, 0.40 + 0.30 * excess)
                penalty += config.jump_penalty * (1.0 + min(excess, 2.0))
                critical = dist > config.critical_jump_factor * allowed
    return AnomalyAssessment(min(1.0, score), min(1.0, penalty), tuple(reasons), implied_speed, critical)


@dataclass(frozen=True)
class NodeTrustSnapshot:
    """Immutable trust and quarantine state snapshot for a node."""

    node_id: str
    trust: float
    status: NodeStatus
    last_seen_s: float
    last_valid_obs: TelemetryObservation | None
    quarantined_at_s: float | None = None
    clean_streak: int = 0
    invalid_sig_streak: int = 0
    total_anomalies: int = 0
    last_decay_s: float | None = None


@dataclass(frozen=True)
class QuarantineDecision:
    """Result returned after evaluating an observation for a node."""

    node_id: str
    accepted: bool
    status: NodeStatus
    trust: float
    assessment: AnomalyAssessment
    rehabilitated: bool = False


def _apply_idle_decay(rec: NodeTrustSnapshot, now_s: float, cfg: QuarantineConfig) -> NodeTrustSnapshot:
    """Decay trust exponentially when silence exceeds stale_grace_s."""
    start_s = rec.last_seen_s + cfg.stale_grace_s
    if rec.last_decay_s is not None:
        start_s = max(start_s, rec.last_decay_s)
    if now_s <= start_s or cfg.trust_decay_rate_per_s == 0.0:
        return rec
    decayed = rec.trust * math.exp(-cfg.trust_decay_rate_per_s * (now_s - start_s))
    status = rec.status
    q_at = rec.quarantined_at_s
    if status != NodeStatus.QUARANTINED:
        if decayed < cfg.quarantine_threshold:
            status, q_at = NodeStatus.QUARANTINED, now_s
        elif decayed < cfg.probation_threshold:
            status = NodeStatus.PROBATION
    return replace(rec, trust=decayed, status=status, quarantined_at_s=q_at, last_decay_s=now_s)


def _apply_anomaly(
    rec: NodeTrustSnapshot, obs: TelemetryObservation, ev: AnomalyAssessment, cfg: QuarantineConfig
) -> NodeTrustSnapshot:
    """Apply trust penalty and latch quarantine on threshold or critical breach."""
    trust = max(0.0, rec.trust - ev.penalty)
    sig_streak = rec.invalid_sig_streak + 1 if AnomalyReason.INVALID_SIGNATURE in ev.reasons else 0
    latch = ev.critical or trust < cfg.quarantine_threshold or sig_streak >= cfg.critical_sig_failures
    status = NodeStatus.QUARANTINED if (rec.status == NodeStatus.QUARANTINED or latch) else (
        NodeStatus.PROBATION if trust < cfg.probation_threshold else NodeStatus.TRUSTED
    )
    untrusted_ts = AnomalyReason.INVALID_SIGNATURE in ev.reasons or AnomalyReason.TIMESTAMP_REPLAY in ev.reasons
    ts = rec.last_seen_s if untrusted_ts else obs.timestamp_s
    q_at = (ts if rec.quarantined_at_s is None else max(rec.quarantined_at_s, ts)) if status == NodeStatus.QUARANTINED else rec.quarantined_at_s
    last_seen_s = rec.last_seen_s if untrusted_ts else max(rec.last_seen_s, obs.timestamp_s)
    last_decay_s = rec.last_decay_s if (untrusted_ts or rec.last_decay_s is None) else max(rec.last_decay_s, obs.timestamp_s)
    return replace(
        rec,
        trust=trust,
        status=status,
        last_seen_s=last_seen_s,
        quarantined_at_s=q_at,
        clean_streak=0,
        invalid_sig_streak=sig_streak,
        total_anomalies=rec.total_anomalies + 1,
        last_decay_s=last_decay_s,
    )


def _apply_clean(
    rec: NodeTrustSnapshot, obs: TelemetryObservation, cfg: QuarantineConfig
) -> tuple[NodeTrustSnapshot, bool]:
    """Advance clean streak, recover trust, and unlatch quarantine after cooldown."""
    last_decay_s = None if rec.last_decay_s is None else max(rec.last_decay_s, obs.timestamp_s)
    if rec.status != NodeStatus.QUARANTINED:
        trust = min(1.0, rec.trust + cfg.recovery_step)
        status = NodeStatus.TRUSTED if trust >= cfg.probation_threshold else NodeStatus.PROBATION
        nxt = replace(
            rec, trust=trust, status=status, last_seen_s=obs.timestamp_s,
            last_valid_obs=obs, clean_streak=rec.clean_streak + 1, invalid_sig_streak=0, last_decay_s=last_decay_s,
        )
        return nxt, False
    cooldown_ok = rec.quarantined_at_s is not None and (obs.timestamp_s - rec.quarantined_at_s) >= cfg.cooldown_s
    trust = min(1.0, rec.trust + cfg.recovery_step) if cooldown_ok else rec.trust
    streak = rec.clean_streak + 1 if cooldown_ok else 0
    rehab = cooldown_ok and streak >= cfg.rehab_clean_streak and trust >= cfg.rehab_threshold
    status = (NodeStatus.TRUSTED if trust >= cfg.probation_threshold else NodeStatus.PROBATION) if rehab else NodeStatus.QUARANTINED
    nxt = replace(
        rec, trust=trust, status=status, last_seen_s=obs.timestamp_s, last_valid_obs=obs,
        quarantined_at_s=None if rehab else rec.quarantined_at_s, clean_streak=streak,
        invalid_sig_streak=0, last_decay_s=last_decay_s,
    )
    return nxt, rehab


class SwarmQuarantineGuard:
    """Tracks per-node trust decay, anomaly scoring, and quarantine latches."""

    def __init__(self, config: QuarantineConfig | None = None) -> None:
        self._config = config or QuarantineConfig()
        self._nodes: dict[str, NodeTrustSnapshot] = {}

    @property
    def config(self) -> QuarantineConfig:
        """Return active quarantine configuration."""
        return self._config

    def ingest(self, obs: TelemetryObservation) -> QuarantineDecision:
        """Evaluate an observation, update trust/latch state, and return decision."""
        rec = self._nodes.get(obs.node_id)
        is_new = rec is None
        if rec is None:
            init_status = NodeStatus.TRUSTED if self._config.initial_trust >= self._config.probation_threshold else NodeStatus.PROBATION
            rec = NodeTrustSnapshot(obs.node_id, self._config.initial_trust, init_status, obs.timestamp_s, None)
        elif rec.last_valid_obs is not None and obs == rec.last_valid_obs:
            neutral = AnomalyAssessment(0.0, 0.0, (), 0.0, False)
            return QuarantineDecision(obs.node_id, False, rec.status, rec.trust, neutral, False)
        ev = assess_observation(obs, rec.last_valid_obs, self._config)
        untrusted_ts = AnomalyReason.INVALID_SIGNATURE in ev.reasons or AnomalyReason.TIMESTAMP_REPLAY in ev.reasons
        if not is_new and not untrusted_ts:
            rec = _apply_idle_decay(rec, obs.timestamp_s, self._config)
        if ev.reasons:
            nxt, rehab = _apply_anomaly(rec, obs, ev, self._config), False
        else:
            nxt, rehab = _apply_clean(rec, obs, self._config)
        self._nodes[obs.node_id] = nxt
        accepted = nxt.status != NodeStatus.QUARANTINED and not ev.reasons
        return QuarantineDecision(obs.node_id, accepted, nxt.status, nxt.trust, ev, rehab)

    def snapshot(self, node_id: str) -> NodeTrustSnapshot | None:
        """Return immutable trust snapshot for node_id, if tracked."""
        return self._nodes.get(node_id)

    def is_quarantined(self, node_id: str) -> bool:
        """Return True if node_id is currently latched in quarantine."""
        rec = self._nodes.get(node_id)
        return rec is not None and rec.status == NodeStatus.QUARANTINED

    def apply_trust_decay(self, now_s: float) -> dict[str, NodeStatus]:
        """Sweep all tracked nodes and apply idle trust decay up to now_s."""
        if not math.isfinite(now_s):
            raise ValueError("now_s must be finite")
        updated: dict[str, NodeStatus] = {}
        for nid, rec in list(self._nodes.items()):
            decayed = _apply_idle_decay(rec, now_s, self._config)
            self._nodes[nid] = decayed
            updated[nid] = decayed.status
        return updated

    def quarantine_node(self, node_id: str, now_s: float) -> NodeTrustSnapshot:
        """Manually latch node_id into quarantine at now_s."""
        if not node_id or not node_id.strip() or not math.isfinite(now_s):
            raise ValueError("node_id must be non-empty and now_s must be finite")
        rec = self._nodes.get(node_id)
        if rec is None:
            nxt = NodeTrustSnapshot(node_id, 0.0, NodeStatus.QUARANTINED, now_s, None, now_s, 0, 0, 1)
        else:
            nxt = replace(
                rec, trust=min(rec.trust, self._config.quarantine_threshold * 0.5),
                status=NodeStatus.QUARANTINED, quarantined_at_s=now_s, clean_streak=0,
            )
        self._nodes[node_id] = nxt
        return nxt

    def rehabilitate_node(self, node_id: str, now_s: float, trust: float | None = None) -> NodeTrustSnapshot:
        """Manually unlatch node_id to probation/trusted at now_s."""
        if not math.isfinite(now_s):
            raise ValueError("now_s must be finite")
        rec = self._nodes[node_id]
        target_trust = self._config.rehab_threshold if trust is None else trust
        if not math.isfinite(target_trust) or not 0.0 <= target_trust <= 1.0:
            raise ValueError("trust must be in [0.0, 1.0]")
        status = NodeStatus.TRUSTED if target_trust >= self._config.probation_threshold else NodeStatus.PROBATION
        nxt = replace(
            rec, trust=target_trust, status=status, last_seen_s=now_s,
            quarantined_at_s=None, clean_streak=0, invalid_sig_streak=0, last_decay_s=None,
        )
        self._nodes[node_id] = nxt
        return nxt

    def trusted_nodes(self) -> list[str]:
        """Return sorted node IDs currently in TRUSTED status."""
        return sorted(nid for nid, rec in self._nodes.items() if rec.status == NodeStatus.TRUSTED)

    def quarantined_nodes(self) -> list[str]:
        """Return sorted node IDs currently latched in QUARANTINED status."""
        return sorted(nid for nid, rec in self._nodes.items() if rec.status == NodeStatus.QUARANTINED)
