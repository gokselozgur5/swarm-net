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
        if self.position_tolerance_m < 0.0 or self.cooldown_s < 0.0 or self.trust_decay_rate_per_s < 0.0:
            raise ValueError("tolerance, cooldown, and decay rate must be non-negative")
        if self.critical_sig_failures < 1 or self.rehab_clean_streak < 1 or self.critical_jump_factor < 1.0:
            raise ValueError("failure counts >= 1 and critical_jump_factor >= 1.0 required")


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
    reasons: list[AnomalyReason] = []
    score, penalty, implied_speed, critical = 0.0, 0.0, 0.0, False
    if not obs.signature_valid:
        reasons.append(AnomalyReason.INVALID_SIGNATURE)
        score += 0.60
        penalty += config.invalid_sig_penalty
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
                excess = (dist - allowed) / max(allowed, 1.0)
                reasons.append(AnomalyReason.POSITION_JUMP)
                score += min(1.0, 0.40 + 0.30 * excess)
                penalty += config.jump_penalty * (1.0 + min(excess, 2.0))
                critical = dist > config.critical_jump_factor * allowed
    return AnomalyAssessment(min(1.0, score), min(1.0, penalty), tuple(reasons), implied_speed, critical)
