import math
import pytest

from swarm_net.heartbeat_timeout_fsm import (
    HeartbeatTimeoutConfig,
    HeartbeatTimeoutFsm,
    LinkState,
)


def test_rejects_invalid_config() -> None:
    with pytest.raises(ValueError):
        HeartbeatTimeoutConfig(0.0, 2.0, 2)
    with pytest.raises(ValueError):
        HeartbeatTimeoutConfig(math.nan, 2.0, 2)
    with pytest.raises(ValueError):
        HeartbeatTimeoutConfig(1.0, 1.0, 2)
    with pytest.raises(ValueError):
        HeartbeatTimeoutConfig(1.0, math.inf, 2)
    with pytest.raises(ValueError):
        HeartbeatTimeoutConfig(1.0, 2.0, 0)


def test_transitions_degraded_lost_and_hysteresis_recovery() -> None:
    cfg = HeartbeatTimeoutConfig(1.0, 3.0, 2)
    fsm = HeartbeatTimeoutFsm(cfg, 10.0)
    assert fsm.state == LinkState.HEALTHY
    assert fsm.tick(11.0) == LinkState.DEGRADED
    assert fsm.tick(13.5) == LinkState.LOST
    assert fsm.lost_duration_s(14.5) == pytest.approx(1.5)
    assert fsm.on_heartbeat(14.5) == LinkState.LOST
    assert fsm.on_heartbeat(15.0) == LinkState.HEALTHY
    assert fsm.lost_duration_s(15.0) == 0.0


def test_rejects_non_monotonic_or_non_finite_time() -> None:
    cfg = HeartbeatTimeoutConfig(1.0, 3.0, 2)
    fsm = HeartbeatTimeoutFsm(cfg, 10.0)
    with pytest.raises(ValueError):
        fsm.tick(9.5)
    with pytest.raises(ValueError):
        fsm.on_heartbeat(math.nan)
