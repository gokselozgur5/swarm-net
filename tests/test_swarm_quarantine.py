"""Unit tests for Byzantine and spoofed node quarantine with trust decay."""

from dataclasses import replace

import pytest

from swarm_net.swarm_quarantine import (
    AnomalyReason,
    NodeStatus,
    QuarantineConfig,
    SwarmQuarantineGuard,
    TelemetryObservation,
    assess_observation,
)


def test_config_and_observation_validation() -> None:
    with pytest.raises(ValueError):
        QuarantineConfig(quarantine_threshold=0.8, probation_threshold=0.7)
    with pytest.raises(ValueError):
        QuarantineConfig(max_speed_mps=0.0)
    with pytest.raises(ValueError):
        QuarantineConfig(initial_trust=1.5)
    with pytest.raises(ValueError):
        TelemetryObservation("", 1.0, (0.0, 0.0, 0.0))
    with pytest.raises(ValueError):
        TelemetryObservation("uav-1", float("nan"), (0.0, 0.0, 0.0))
    with pytest.raises(ValueError):
        TelemetryObservation("uav-1", 1.0, (0.0, float("inf"), 0.0))


def test_nominal_motion_stays_trusted() -> None:
    guard = SwarmQuarantineGuard(QuarantineConfig(initial_trust=0.75, recovery_step=0.1))
    d1 = guard.ingest(TelemetryObservation("uav-1", 1.0, (0.0, 0.0, 10.0)))
    d2 = guard.ingest(TelemetryObservation("uav-1", 2.0, (20.0, 0.0, 10.0)))
    assert d1.accepted and d1.status == NodeStatus.TRUSTED
    assert d2.accepted and d2.trust == pytest.approx(0.95)
    assert d2.assessment.reasons == ()
    assert d2.assessment.implied_speed_mps == pytest.approx(20.0)
    assert guard.trusted_nodes() == ["uav-1"]
    assert guard.quarantined_nodes() == []


def test_invalid_signature_latches_without_poisoning_anchor() -> None:
    guard = SwarmQuarantineGuard(QuarantineConfig(critical_sig_failures=2))
    guard.ingest(TelemetryObservation("uav-2", 1.0, (0.0, 0.0, 10.0)))
    bad1 = guard.ingest(TelemetryObservation("uav-2", 2.0, (9999.0, 0.0, 10.0), signature_valid=False))
    assert not bad1.accepted and bad1.status == NodeStatus.PROBATION
    assert AnomalyReason.INVALID_SIGNATURE in bad1.assessment.reasons
    assert guard.snapshot("uav-2").last_valid_obs.position == (0.0, 0.0, 10.0)

    bad2 = guard.ingest(TelemetryObservation("uav-2", 3.0, (10.0, 0.0, 10.0), signature_valid=False))
    assert not bad2.accepted and bad2.status == NodeStatus.QUARANTINED
    assert guard.is_quarantined("uav-2") and guard.quarantined_nodes() == ["uav-2"]


def test_position_jump_and_replay_penalize_and_latch() -> None:
    cfg = QuarantineConfig(max_speed_mps=20.0, position_tolerance_m=2.0, critical_jump_factor=3.0)
    guard = SwarmQuarantineGuard(cfg)
    guard.ingest(TelemetryObservation("uav-3", 1.0, (0.0, 0.0, 5.0)))
    replay = guard.ingest(TelemetryObservation("uav-3", 1.0, (1.0, 0.0, 5.0)))
    assert not replay.accepted and replay.assessment.reasons == (AnomalyReason.TIMESTAMP_REPLAY,)
    assert replay.trust == pytest.approx(0.70)

    mild_jump = guard.ingest(TelemetryObservation("uav-3", 2.0, (35.0, 0.0, 5.0)))
    assert not mild_jump.accepted and AnomalyReason.POSITION_JUMP in mild_jump.assessment.reasons
    assert mild_jump.status in (NodeStatus.PROBATION, NodeStatus.QUARANTINED)

    crit = guard.ingest(TelemetryObservation("uav-3", 3.0, (500.0, 0.0, 5.0)))
    assert crit.assessment.critical and crit.status == NodeStatus.QUARANTINED


def test_quarantine_cooldown_and_rehabilitation() -> None:
    cfg = QuarantineConfig(
        max_speed_mps=50.0, cooldown_s=10.0, rehab_clean_streak=3,
        recovery_step=0.20, rehab_threshold=0.75, critical_sig_failures=2,
    )
    guard = SwarmQuarantineGuard(cfg)
    guard.ingest(TelemetryObservation("uav-4", 1.0, (0.0, 0.0, 0.0)))
    guard.ingest(TelemetryObservation("uav-4", 2.0, (1.0, 0.0, 0.0), signature_valid=False))
    guard.ingest(TelemetryObservation("uav-4", 3.0, (2.0, 0.0, 0.0), signature_valid=False))
    assert guard.is_quarantined("uav-4")

    during_cooldown = guard.ingest(TelemetryObservation("uav-4", 8.0, (10.0, 0.0, 0.0)))
    assert not during_cooldown.accepted and during_cooldown.status == NodeStatus.QUARANTINED

    for idx, t_s in enumerate((13.0, 14.0, 15.0)):
        step = guard.ingest(TelemetryObservation("uav-4", t_s, (20.0 + idx * 5.0, 0.0, 0.0)))
        assert not step.accepted and not step.rehabilitated

    done = guard.ingest(TelemetryObservation("uav-4", 16.0, (35.0, 0.0, 0.0)))
    assert done.rehabilitated and done.accepted and done.status == NodeStatus.TRUSTED


def test_idle_trust_decay_and_manual_overrides() -> None:
    cfg = QuarantineConfig(stale_grace_s=5.0, trust_decay_rate_per_s=0.1, quarantine_threshold=0.35, probation_threshold=0.70)
    guard = SwarmQuarantineGuard(cfg)
    guard.ingest(TelemetryObservation("uav-5", 0.0, (0.0, 0.0, 0.0)))
    assert guard.apply_trust_decay(10.0)["uav-5"] == NodeStatus.PROBATION
    first_trust = guard.snapshot("uav-5").trust
    guard.apply_trust_decay(10.0)
    assert guard.snapshot("uav-5").trust == pytest.approx(first_trust)
    assert guard.apply_trust_decay(20.0)["uav-5"] == NodeStatus.QUARANTINED

    guard.quarantine_node("uav-6", 21.0)
    assert guard.is_quarantined("uav-6")
    snap = guard.rehabilitate_node("uav-6", 22.0, trust=0.80)
    assert not guard.is_quarantined("uav-6") and snap.status == NodeStatus.TRUSTED


def test_frame_before_last_decay_sweep_does_not_redecay() -> None:
    cfg = QuarantineConfig(stale_grace_s=5.0, trust_decay_rate_per_s=0.02, replay_penalty=0.0, recovery_step=0.0)
    guard = SwarmQuarantineGuard(cfg)
    guard.ingest(TelemetryObservation("uav-replay", 0.0, (0.0, 0.0, 0.0)))
    assert guard.apply_trust_decay(50.0)["uav-replay"] == NodeStatus.PROBATION
    decayed_trust = guard.snapshot("uav-replay").trust

    replay = guard.ingest(TelemetryObservation("uav-replay", 0.0, (1.0, 0.0, 0.0)))
    assert replay.assessment.reasons == (AnomalyReason.TIMESTAMP_REPLAY,)
    assert guard.apply_trust_decay(50.0)["uav-replay"] == NodeStatus.PROBATION
    assert guard.snapshot("uav-replay").trust == pytest.approx(decayed_trust)

    guard.ingest(TelemetryObservation("uav-late", 0.0, (0.0, 0.0, 0.0)))
    guard.apply_trust_decay(50.0)
    late_trust = guard.snapshot("uav-late").trust
    late_ok = guard.ingest(TelemetryObservation("uav-late", 30.0, (1.0, 0.0, 0.0)))
    assert late_ok.accepted
    assert guard.apply_trust_decay(50.0)["uav-late"] == NodeStatus.PROBATION
    assert guard.snapshot("uav-late").trust == pytest.approx(late_trust)


def test_exact_duplicate_frame_is_ignored_without_penalty() -> None:
    guard = SwarmQuarantineGuard()
    obs = TelemetryObservation("uav-dup", 1.0, (0.0, 0.0, 10.0))
    first = guard.ingest(obs)
    assert first.accepted and first.status == NodeStatus.TRUSTED
    snap_before = guard.snapshot("uav-dup")

    for _ in range(3):
        dup = guard.ingest(obs)
        assert not dup.accepted
        assert dup.assessment.reasons == ()
        assert dup.assessment.penalty == 0.0
        assert dup.status == NodeStatus.TRUSTED
        assert dup.trust == pytest.approx(1.0)
        assert guard.snapshot("uav-dup") == snap_before

    for step in range(2, 7):
        frame = TelemetryObservation("uav-dup", float(step), (float(step), 0.0, 10.0))
        d_first = guard.ingest(frame)
        d_second = guard.ingest(frame)
        assert d_first.accepted and d_first.status == NodeStatus.TRUSTED
        assert not d_second.accepted and d_second.assessment.reasons == ()
        assert d_second.trust == pytest.approx(1.0)

    equiv = guard.ingest(TelemetryObservation("uav-dup", 6.0, (9.0, 0.0, 10.0)))
    assert not equiv.accepted and equiv.assessment.reasons == (AnomalyReason.TIMESTAMP_REPLAY,)
    older = guard.ingest(TelemetryObservation("uav-dup", 5.0, (5.0, 0.0, 10.0)))
    assert not older.accepted and older.assessment.reasons == (AnomalyReason.TIMESTAMP_REPLAY,)


def test_future_dated_unsigned_frame_does_not_lock_out_honest_node() -> None:
    guard = SwarmQuarantineGuard()
    for t in range(5):
        guard.ingest(TelemetryObservation("uav-honest", float(t), (float(t), 0.0, 10.0)))
    forged = guard.ingest(TelemetryObservation("uav-honest", 1e9, (5.0, 0.0, 10.0), signature_valid=False))
    snap = guard.snapshot("uav-honest")
    assert snap is not None and snap.last_seen_s == 4.0 and snap.quarantined_at_s is None
    assert not forged.accepted and forged.status == NodeStatus.PROBATION
    for t in range(5, 10):
        dec = guard.ingest(TelemetryObservation("uav-honest", float(t), (float(t), 0.0, 10.0)))
    assert dec.accepted and dec.status == NodeStatus.TRUSTED


def test_old_dated_anomalous_frame_does_not_skip_cooldown() -> None:
    guard = SwarmQuarantineGuard()
    for t in range(100):
        guard.ingest(TelemetryObservation("uav-cool", float(t), (float(t), 0.0, 10.0)))
    jump = guard.ingest(TelemetryObservation("uav-cool", 100.0, (500.0, 0.0, 10.0)))
    assert jump.status == NodeStatus.QUARANTINED
    guard.ingest(TelemetryObservation("uav-cool", 0.5, (0.5, 0.0, 10.0)))
    guard.ingest(TelemetryObservation("uav-cool", 0.5, (0.5, 0.0, 10.0), signature_valid=False))
    snap = guard.snapshot("uav-cool")
    assert snap is not None and snap.quarantined_at_s == 100.0 and snap.last_seen_s == 100.0
    for t in range(101, 115):
        dec = guard.ingest(TelemetryObservation("uav-cool", float(t), (float(t), 0.0, 10.0)))
        assert dec.status == NodeStatus.QUARANTINED and not dec.accepted
    rehab_at = None
    for t in range(115, 130):
        dec = guard.ingest(TelemetryObservation("uav-cool", float(t), (float(t), 0.0, 10.0)))
        if dec.rehabilitated:
            rehab_at = t
            break
    assert rehab_at is not None and rehab_at >= 115





@pytest.mark.parametrize(
    "kwargs",
    [
        {"stale_grace_s": -1.0},
        {"stale_grace_s": float("nan")},
        {"trust_decay_rate_per_s": float("nan")},
        {"cooldown_s": float("inf")},
        {"position_tolerance_m": float("nan")},
        {"critical_jump_factor": float("nan")},
    ],
)
def test_config_rejects_non_finite_or_negative_timing_fields(kwargs: dict[str, float]) -> None:
    with pytest.raises(ValueError):
        QuarantineConfig(**kwargs)


def test_position_jump_below_excess_floor_is_rejected() -> None:
    prev = TelemetryObservation("n", 0.0, (0.0, 0.0, 0.0))
    wide = replace(QuarantineConfig(), position_tolerance_m=2.0, max_speed_mps=45.0)
    jumped = assess_observation(TelemetryObservation("n", 1.0, (50.0, 0.0, 0.0)), prev, wide)
    assert jumped.anomaly_score == pytest.approx(0.41914893617021276)

    edge = replace(QuarantineConfig(), position_tolerance_m=0.0, max_speed_mps=45.0)
    boundary = assess_observation(
        TelemetryObservation("n", 1.0 / 45.0, (1.1, 0.0, 0.0)), prev, edge,
    )
    assert boundary.anomaly_score == pytest.approx(0.43000000000000005)

    with pytest.raises(ValueError, match="allowed jump must be at least 1"):
        assess_observation(
            TelemetryObservation("n", 0.5 / 45.0, (0.6, 0.0, 0.0)), prev, edge,
        )
