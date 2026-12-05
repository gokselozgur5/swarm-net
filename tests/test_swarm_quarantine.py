"""Unit tests for Byzantine and spoofed node quarantine with trust decay."""

import pytest

from swarm_net.swarm_quarantine import (
    AnomalyReason,
    NodeStatus,
    QuarantineConfig,
    SwarmQuarantineGuard,
    TelemetryObservation,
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
