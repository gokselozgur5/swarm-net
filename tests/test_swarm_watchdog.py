"""Unit tests for multi-subsystem heartbeat and deadman watchdog."""

import pytest

from swarm_net.swarm_watchdog import (
    RecoveryAction,
    SubsystemHealth,
    SubsystemPolicy,
    SwarmWatchdog,
)


def test_policy_and_input_validation() -> None:
    with pytest.raises(ValueError):
        SubsystemPolicy("", timeout_s=1.0)
    with pytest.raises(ValueError):
        SubsystemPolicy("imu", timeout_s=0.0)
    with pytest.raises(ValueError):
        SubsystemPolicy("imu", timeout_s=2.0, deadman_timeout_s=1.5)
    with pytest.raises(ValueError):
        SubsystemPolicy("imu", timeout_s=2.0, warning_ratio=0.0)
    with pytest.raises(ValueError):
        SubsystemPolicy("imu", timeout_s=2.0, recover_streak=0)
    with pytest.raises(ValueError):
        SubsystemPolicy("imu", timeout_s=2.0, escalation_ladder=())


def test_registration_and_monotonic_heartbeat() -> None:
    imu = SubsystemPolicy("imu", timeout_s=2.0)
    wd = SwarmWatchdog(default_policies=(imu,))
    wd.register_node("uav-1", timestamp_s=10.0)
    snap = wd.heartbeat("uav-1", "imu", timestamp_s=11.0)
    assert snap.health == SubsystemHealth.HEALTHY
    assert snap.current_action == RecoveryAction.NONE
    with pytest.raises(ValueError):
        wd.heartbeat("uav-1", "imu", timestamp_s=10.5)
    with pytest.raises(KeyError):
        wd.heartbeat("missing", "imu", timestamp_s=12.0)
    with pytest.raises(KeyError):
        wd.heartbeat("uav-1", "lidar", timestamp_s=12.0)


def test_per_subsystem_timeout_and_escalation_ladder() -> None:
    imu = SubsystemPolicy(
        "imu",
        timeout_s=2.0,
        deadman_timeout_s=6.0,
        warning_ratio=0.75,
        escalation_interval_s=1.0,
        escalation_ladder=(
            RecoveryAction.WARN,
            RecoveryAction.RESTART_SUBSYSTEM,
            RecoveryAction.RTL,
        ),
    )
    radio = SubsystemPolicy("radio", timeout_s=5.0, deadman_timeout_s=10.0)
    wd = SwarmWatchdog(default_policies=(imu, radio))
    wd.register_node("uav-1", timestamp_s=0.0)

    warn_events = wd.evaluate(1.6)
    assert len(warn_events) == 1
    assert warn_events[0].subsystem == "imu"
    assert warn_events[0].new_health == SubsystemHealth.DEGRADED
    assert warn_events[0].action == RecoveryAction.WARN

    t_events = wd.evaluate(2.2)
    assert len(t_events) == 1
    assert t_events[0].new_health == SubsystemHealth.TIMED_OUT
    assert t_events[0].action == RecoveryAction.WARN
    assert wd.snapshot("uav-1", "radio", 2.2).health == SubsystemHealth.HEALTHY

    esc_events = wd.evaluate(3.3)
    assert len(esc_events) == 1
    assert esc_events[0].escalation_level == 2
    assert esc_events[0].action == RecoveryAction.RESTART_SUBSYSTEM

    wd.heartbeat("uav-1", "radio", timestamp_s=3.3)
    max_events = wd.evaluate(4.4)
    assert len(max_events) == 1
    assert max_events[0].escalation_level == 3
    assert max_events[0].action == RecoveryAction.RTL
    assert wd.evaluate(5.5) == []


def test_deadman_trip_recovery_hysteresis_and_reset() -> None:
    policy = SubsystemPolicy(
        "nav",
        timeout_s=2.0,
        deadman_timeout_s=4.0,
        recover_streak=2,
        escalation_ladder=(
            RecoveryAction.WARN,
            RecoveryAction.FAILSAFE_HOLD,
            RecoveryAction.EMERGENCY_LAND,
        ),
    )
    wd = SwarmWatchdog()
    wd.register_subsystem("uav-2", policy, timestamp_s=0.0)

    dead_events = wd.evaluate(4.5)
    assert len(dead_events) == 1
    assert dead_events[0].new_health == SubsystemHealth.DEAD
    assert dead_events[0].action == RecoveryAction.FAILSAFE_HOLD
    snap = wd.snapshot("uav-2", "nav", 4.5)
    assert snap.deadman_tripped and snap.timeout_count == 1

    s1 = wd.heartbeat("uav-2", "nav", timestamp_s=5.0)
    assert s1.health == SubsystemHealth.DEAD and s1.clean_streak == 1
    s2 = wd.heartbeat("uav-2", "nav", timestamp_s=5.5)
    assert s2.health == SubsystemHealth.HEALTHY
    assert s2.current_action == RecoveryAction.NONE
    assert s2.recovery_count == 1 and not s2.deadman_tripped

    deg = wd.heartbeat("uav-2", "nav", timestamp_s=6.0, degraded=True)
    assert deg.health == SubsystemHealth.DEGRADED
    assert deg.current_action == RecoveryAction.WARN
    reset = wd.reset_subsystem("uav-2", "nav", timestamp_s=6.5)
    assert reset.health == SubsystemHealth.HEALTHY
    assert reset.current_action == RecoveryAction.NONE


def test_read_apis_agree_at_explicit_timestamp() -> None:
    policy = SubsystemPolicy("diag", timeout_s=2.0, deadman_timeout_s=4.0)
    query_s = 8.0

    def assert_agree(wd: SwarmWatchdog) -> None:
        individual = wd.snapshot("uav-1", "diag", query_s).health
        node = wd.node_health("uav-1", query_s)["diag"].health
        summary = wd.fleet_summary(query_s)
        assert summary.total_subsystems == 1
        if summary.dead_count == 1:
            aggregate = SubsystemHealth.DEAD
        elif summary.timed_out_count == 1:
            aggregate = SubsystemHealth.TIMED_OUT
        elif summary.degraded_count == 1:
            aggregate = SubsystemHealth.DEGRADED
        else:
            aggregate = SubsystemHealth.HEALTHY
        assert individual == node == aggregate

    wd_a = SwarmWatchdog()
    wd_a.register_subsystem("uav-1", policy, timestamp_s=0.0)
    assert_agree(wd_a)
    assert wd_a.snapshot("uav-1", "diag", query_s).health == SubsystemHealth.DEAD
    assert_agree(wd_a)

    wd_b = SwarmWatchdog()
    wd_b.register_subsystem("uav-1", policy, timestamp_s=0.0)
    assert_agree(wd_b)
    assert wd_b.fleet_summary(query_s).dead_count == 1
    assert_agree(wd_b)

    wd_c = SwarmWatchdog()
    wd_c.register_subsystem("uav-1", policy, timestamp_s=0.0)
    before = len(wd_c.events())
    assert_agree(wd_c)
    assert_agree(wd_c)
    assert len(wd_c.events()) == before

    wd_d = SwarmWatchdog()
    wd_d.register_subsystem("uav-1", policy, timestamp_s=0.0)
    transitioned = wd_d.evaluate(query_s)
    assert len(transitioned) == 1
    assert wd_d.evaluate(query_s) == []
    assert len(wd_d.events()) == 1


def test_historical_read_ignores_later_transition() -> None:
    policy = SubsystemPolicy("diag", timeout_s=4.0)
    wd = SwarmWatchdog()
    wd.register_subsystem("uav-1", policy, timestamp_s=0.0)
    assert wd.snapshot("uav-1", "diag", 0.0).health == SubsystemHealth.HEALTHY
    early = wd.snapshot("uav-1", "diag", 1.0)
    assert early.health == wd.node_health("uav-1", 1.0)["diag"].health == SubsystemHealth.HEALTHY
    assert wd.fleet_summary(1.0).dead_count == 0
    wd.evaluate(20.0)
    dead = wd.snapshot("uav-1", "diag", 20.0)
    assert dead.health == wd.node_health("uav-1", 20.0)["diag"].health == SubsystemHealth.DEAD
    assert wd.fleet_summary(20.0).dead_count == 1
    for read in (
        lambda: wd.snapshot("uav-1", "diag", 0.0),
        lambda: wd.snapshot("uav-1", "diag", 1.0),
        lambda: wd.node_health("uav-1", 1.0),
        lambda: wd.fleet_summary(1.0),
    ):
        with pytest.raises(ValueError, match="history unavailable"):
            read()
    counters = dead.timeout_count
    event_n = len(wd.events())
    assert wd.snapshot("uav-1", "diag").timeout_count == counters
    wd.node_health("uav-1")
    wd.fleet_summary()
    assert wd.snapshot("uav-1", "diag").timeout_count == counters
    assert len(wd.events()) == event_n


@pytest.mark.parametrize("healthy,failed", [("uav-a", "uav-b"), ("uav-b", "uav-a")])
def test_fleet_health_summary_alerts_and_unregister(healthy: str, failed: str) -> None:
    crit = SubsystemPolicy(
        "flight",
        timeout_s=2.0,
        deadman_timeout_s=4.0,
        escalation_ladder=(RecoveryAction.WARN, RecoveryAction.KILL_SWITCH),
        critical=True,
    )
    aux = SubsystemPolicy("cam", timeout_s=2.0, critical=False)
    wd = SwarmWatchdog(default_policies=(crit, aux))
    wd.register_node("uav-a", timestamp_s=0.0)
    wd.register_node("uav-b", timestamp_s=0.0)

    wd.heartbeat(healthy, "flight", timestamp_s=3.5)
    wd.heartbeat(healthy, "cam", timestamp_s=3.5)
    wd.heartbeat(failed, "cam", timestamp_s=1.0)

    summary = wd.fleet_summary(timestamp_s=4.5)
    assert summary.total_nodes == 2
    assert summary.total_subsystems == 4
    assert summary.healthy_count == 2
    assert summary.timed_out_count == 1
    assert summary.dead_count == 1
    assert summary.highest_action == RecoveryAction.KILL_SWITCH
    assert summary.unhealthy_nodes == (failed,)
    assert summary.dead_nodes == (failed,)
    assert summary.critical_alerts == (f"{failed}:flight:dead:kill_switch",)
    assert set(wd.node_health(healthy, 4.5)) == {"cam", "flight"}
    assert len(wd.events(failed)) == 0
    assert len(wd.evaluate(4.5)) >= 1
    assert len(wd.events(failed)) >= 1
    assert wd.unregister_node(failed)
    assert not wd.unregister_node(failed)
    assert wd.fleet_summary().total_nodes == 1


def test_identical_node_registration_keeps_prior_health() -> None:
    policy = SubsystemPolicy("placeholder", timeout_s=1.0, deadman_timeout_s=2.0)
    extra = SubsystemPolicy("radio", timeout_s=5.0)
    wd = SwarmWatchdog()
    wd.register_node("uav-1", timestamp_s=0.0, policies=(policy,))
    assert wd.evaluate(1.5)
    before = wd.snapshot("uav-1", "placeholder", 1.5)
    history = wd.events("uav-1")
    assert before.health != SubsystemHealth.HEALTHY
    assert history

    wd.register_node("uav-1", timestamp_s=10.0, policies=(policy,))
    after = wd.snapshot("uav-1", "placeholder", 1.5)
    assert after.health == before.health
    assert after.last_heartbeat_s == before.last_heartbeat_s
    assert after.timeout_count == before.timeout_count
    assert wd.events("uav-1") == history

    wd.register_node("uav-1", timestamp_s=10.0, policies=(policy, extra))
    kept = wd.snapshot("uav-1", "placeholder", 1.5)
    assert kept.health == before.health
    assert kept.last_heartbeat_s == before.last_heartbeat_s
    added = wd.snapshot("uav-1", "radio", 10.0)
    assert added.health == SubsystemHealth.HEALTHY
    assert added.last_heartbeat_s == 10.0

    with pytest.raises(ValueError):
        wd.register_node(
            "uav-1",
            timestamp_s=10.0,
            policies=(SubsystemPolicy("placeholder", timeout_s=9.0),),
        )
    still = wd.snapshot("uav-1", "placeholder", 1.5)
    assert still.health == before.health
    assert wd.events("uav-1") == history


def test_history_bound_drops_removed_node_events() -> None:
    policy = SubsystemPolicy("diag", timeout_s=1.0, recover_streak=1)
    wd = SwarmWatchdog(history_limit=3)
    wd.register_subsystem("uav-a", policy, timestamp_s=0.0)
    wd.register_subsystem("uav-b", policy, timestamp_s=0.0)
    ts = 0.0
    for _ in range(3):
        ts += 2.0
        wd.evaluate(ts)
        wd.heartbeat("uav-a", "diag", timestamp_s=ts)
        wd.heartbeat("uav-b", "diag", timestamp_s=ts)
    retained = wd.events()
    assert len(retained) == 3
    assert [event.timestamp_s for event in retained] == sorted(event.timestamp_s for event in retained)
    assert wd.snapshot("uav-a", "diag").health == SubsystemHealth.HEALTHY
    assert wd.unregister_node("uav-b")
    assert wd.events("uav-b") == ()
    assert wd.events() == tuple(event for event in retained if event.node_id == "uav-a")
    full = SwarmWatchdog()
    full.register_subsystem("uav-b", policy, timestamp_s=0.0)
    full.evaluate(2.0)
    assert full.events()
    assert full.unregister_node("uav-b")
    assert full.events() == ()


def test_default_reads_follow_committed_observation_time() -> None:
    policy = SubsystemPolicy("display", timeout_s=10.0)
    wd = SwarmWatchdog(default_policies=(policy,))

    def check(node: str, now: float) -> None:
        events = list(wd.events())
        assert wd.snapshot(node, "display") == wd.snapshot(node, "display", now)
        assert wd.node_health(node) == wd.node_health(node, now)
        assert wd.fleet_summary() == wd.fleet_summary(now)
        assert list(wd.events()) == events

    wd.register_node("first", timestamp_s=5.0)
    check("first", 5.0)
    wd.register_subsystem("second", policy, timestamp_s=6.0)
    check("first", 6.0)
    wd.heartbeat("second", "display", 7.0)
    check("first", 7.0)
    wd.evaluate(8.0)
    wd.reset_subsystem("second", "display", 9.0)
    check("first", 9.0)


@pytest.mark.parametrize("existing", [False, True])
def test_failed_policy_batch_preserves_state_and_allows_retry(existing):
    wd = SwarmWatchdog()
    first = SubsystemPolicy("display", timeout_s=2.0)
    conflicting = SubsystemPolicy("display", timeout_s=3.0)
    extra = SubsystemPolicy("storage", timeout_s=5.0)
    wd.register_subsystem("reference", first, 1.0)
    if existing:
        wd.register_subsystem("sample", first, 1.0)
    before = wd.fleet_summary()
    with pytest.raises(ValueError, match="different policy"):
        wd.register_node("sample", 10.0, (extra, first, conflicting))
    assert wd.fleet_summary() == before
    assert wd.snapshot("reference", "display").age_s == 0.0
    corrected = SubsystemPolicy("storage", timeout_s=6.0)
    wd.register_node("sample", 2.0, (corrected, first, first))
    assert set(wd.node_health("sample")) == {"display", "storage"}


@pytest.mark.parametrize("poll_during_gap", [False, True])
def test_deadman_recovery_requires_timely_heartbeats(poll_during_gap: bool) -> None:
    policy = SubsystemPolicy(
        "sensor", timeout_s=1, deadman_timeout_s=2, recover_streak=2,
        escalation_ladder=(RecoveryAction.WARN, RecoveryAction.FAILSAFE_HOLD),
    )
    wd = SwarmWatchdog()
    wd.register_subsystem("node", policy, timestamp_s=0)
    wd.evaluate(3)
    assert wd.heartbeat("node", "sensor", 10).clean_streak == 1
    if poll_during_gap:
        assert wd.evaluate(109) == []
        assert wd.snapshot("node", "sensor", 109).clean_streak == 0
    late = wd.heartbeat("node", "sensor", 110)
    assert late.health == SubsystemHealth.DEAD
    assert late.current_action == RecoveryAction.FAILSAFE_HOLD
    assert late.deadman_tripped and late.clean_streak == 1
    assert wd.heartbeat("node", "sensor", 110.5).health == SubsystemHealth.HEALTHY


def _imu_history_len(history_limit: int | None) -> int:
    policy = SubsystemPolicy("imu", timeout_s=2.0, warning_ratio=0.75)
    wd = SwarmWatchdog(default_policies=(policy,), history_limit=history_limit)
    wd.register_node("uav-1", timestamp_s=0.0)
    wd.evaluate(1.6)
    wd.evaluate(2.2)
    return len(wd.events())


def test_history_limit_rejects_non_finite_and_keeps_measured_bounds() -> None:
    assert _imu_history_len(1) == 1
    assert _imu_history_len(None) == 2
    with pytest.raises(ValueError):
        _imu_history_len(float("nan"))


def test_recover_streak_rejects_non_finite_and_keeps_measured_heartbeat() -> None:
    policy = SubsystemPolicy(
        "nav",
        timeout_s=2.0,
        deadman_timeout_s=4.0,
        escalation_ladder=(RecoveryAction.WARN,),
        recover_streak=2,
    )
    wd = SwarmWatchdog()
    wd.register_subsystem("uav-2", policy, timestamp_s=0.0)
    wd.evaluate(4.5)
    snap = wd.heartbeat("uav-2", "nav", timestamp_s=5.0)
    assert snap.health == SubsystemHealth.DEAD
    assert snap.clean_streak == 1
    assert snap.recovery_count == 0
    with pytest.raises(ValueError):
        SubsystemPolicy(
            "nav",
            timeout_s=2.0,
            deadman_timeout_s=4.0,
            escalation_ladder=(RecoveryAction.WARN,),
            recover_streak=float("nan"),
        )
