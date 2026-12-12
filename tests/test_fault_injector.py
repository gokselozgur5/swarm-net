"""Unit tests for swarm_net.fault_injector."""

import pytest

from swarm_net.fault_injector import FaultInjector, FaultRule, FaultType
from swarm_net.models import Vec3


def test_packet_drop_respects_window_and_target() -> None:
    injector = FaultInjector(seed=1)
    injector.add_rule(
        FaultRule(
            rule_id="drop-1",
            fault_type=FaultType.PACKET_DROP,
            target_id="uav-1",
            start_time=10.0,
            duration=5.0,
            probability=1.0,
        )
    )
    assert not injector.should_drop_packet(now=9.9, target_id="uav-1")
    assert injector.should_drop_packet(now=12.0, target_id="uav-1")
    assert not injector.should_drop_packet(now=12.0, target_id="uav-2")
    assert not injector.should_drop_packet(now=15.0, target_id="uav-1")
    assert injector.counts[FaultType.PACKET_DROP] == 1


def test_gps_spoof_adds_offset_and_can_be_removed() -> None:
    injector = FaultInjector()
    injector.add_rule(
        FaultRule(
            rule_id="spoof-1",
            fault_type=FaultType.GPS_SPOOF,
            spoof_offset=Vec3(12.5, -4.0, 2.0),
        )
    )
    pos = injector.apply_gps_spoof(Vec3(1.0, 2.0, 3.0), now=1.0, target_id="uav-3")
    assert pos == Vec3(13.5, -2.0, 5.0)
    assert injector.remove_rule("spoof-1")
    assert injector.apply_gps_spoof(Vec3(1.0, 2.0, 3.0), now=1.0) == Vec3(1.0, 2.0, 3.0)


def test_motor_brownout_scales_thrust_and_lists_active() -> None:
    injector = FaultInjector()
    injector.add_rule(
        FaultRule(
            rule_id="brownout-1",
            fault_type=FaultType.MOTOR_BROWNOUT,
            target_id="uav-2",
            brownout_factor=0.4,
        )
    )
    assert injector.apply_motor_brownout(100.0, now=0.0, target_id="uav-2") == 40.0
    assert injector.apply_motor_brownout(100.0, now=0.0, target_id="uav-1") == 100.0
    assert len(injector.active_faults(now=0.0, target_id="uav-2")) == 1


def test_gps_spoof_and_brownout_respect_zero_probability() -> None:
    injector = FaultInjector(seed=7)
    injector.add_rule(
        FaultRule("spoof-0", FaultType.GPS_SPOOF, probability=0.0, spoof_offset=Vec3(50.0, 0.0, 0.0))
    )
    injector.add_rule(
        FaultRule("brownout-0", FaultType.MOTOR_BROWNOUT, probability=0.0, brownout_factor=0.1)
    )
    origin = Vec3(0.0, 0.0, 0.0)
    for _ in range(100):
        assert injector.apply_gps_spoof(origin, now=1.0) == origin
        assert injector.apply_motor_brownout(100.0, now=1.0) == 100.0
    assert injector.counts[FaultType.GPS_SPOOF] == 0
    assert injector.counts[FaultType.MOTOR_BROWNOUT] == 0


def test_gps_spoof_and_brownout_respect_partial_probability() -> None:
    injector = FaultInjector(seed=7)
    injector.add_rule(
        FaultRule("spoof-p", FaultType.GPS_SPOOF, probability=0.3, spoof_offset=Vec3(50.0, 0.0, 0.0))
    )
    injector.add_rule(
        FaultRule("brownout-p", FaultType.MOTOR_BROWNOUT, probability=0.3, brownout_factor=0.1)
    )
    origin = Vec3(0.0, 0.0, 0.0)
    spoofed = sum(injector.apply_gps_spoof(origin, now=1.0) != origin for _ in range(1000))
    brownouts = sum(injector.apply_motor_brownout(100.0, now=1.0) < 100.0 for _ in range(1000))
    assert 200 < spoofed < 400
    assert 200 < brownouts < 400
    assert injector.counts[FaultType.GPS_SPOOF] == spoofed
    assert injector.counts[FaultType.MOTOR_BROWNOUT] == brownouts


def test_nan_timestamp_and_probability_are_inactive_and_never_trigger() -> None:
    nan = float("nan")
    rule = FaultRule("drop-nan", FaultType.PACKET_DROP, probability=nan)
    with pytest.raises(ValueError):
        rule.is_active(nan)

    injector = FaultInjector(seed=1)
    injector.add_rule(rule)
    with pytest.raises(ValueError):
        injector.should_drop_packet(now=1.0)
    assert injector.counts[FaultType.PACKET_DROP] == 0

    injector.add_rule(
        FaultRule("brownout-nan", FaultType.MOTOR_BROWNOUT, probability=1.0, brownout_factor=nan)
    )
    with pytest.raises(ValueError):
        injector.apply_motor_brownout(100.0, now=1.0)
    assert injector.counts[FaultType.MOTOR_BROWNOUT] == 0


def test_packet_drop_window_rejects_non_finite_bounds() -> None:
    rule = FaultRule("drop-window", FaultType.PACKET_DROP, start_time=0.0, duration=5.0)
    assert rule.is_active(1.0) is True
    assert rule.is_active(5.0) is False
    with pytest.raises(ValueError):
        rule.is_active(float("nan"))
    nan_start = FaultRule(
        "drop-nan-start", FaultType.PACKET_DROP, start_time=float("nan"), duration=5.0
    )
    with pytest.raises(ValueError):
        nan_start.is_active(1.0)
    nan_duration = FaultRule(
        "drop-nan-duration", FaultType.PACKET_DROP, start_time=0.0, duration=float("nan")
    )
    with pytest.raises(ValueError):
        nan_duration.is_active(1.0)
    open_ended = FaultRule("drop-open", FaultType.PACKET_DROP, start_time=0.0, duration=None)
    assert open_ended.is_active(100.0) is True


def test_non_finite_probability_raises_and_does_not_count() -> None:
    sure = FaultInjector(seed=1)
    sure.add_rule(
        FaultRule(
            "drop-sure",
            FaultType.PACKET_DROP,
            start_time=0.0,
            duration=5.0,
            probability=1.0,
        )
    )
    assert sure.should_drop_packet(1.0) is True

    skipped = FaultInjector(seed=1)
    skipped.add_rule(
        FaultRule(
            "drop-nan",
            FaultType.PACKET_DROP,
            start_time=0.0,
            duration=5.0,
            probability=float("nan"),
        )
    )
    with pytest.raises(ValueError):
        skipped.should_drop_packet(1.0)
    assert skipped.counts[FaultType.PACKET_DROP] == 0


def test_non_finite_brownout_factor_raises_and_does_not_count() -> None:
    sure = FaultInjector(seed=1)
    sure.add_rule(
        FaultRule(
            "brownout-sure",
            FaultType.MOTOR_BROWNOUT,
            start_time=0.0,
            duration=5.0,
            probability=1.0,
            brownout_factor=0.5,
        )
    )
    assert sure.apply_motor_brownout(10.0, 1.0) == 5.0

    skipped = FaultInjector(seed=1)
    skipped.add_rule(
        FaultRule(
            "brownout-nan",
            FaultType.MOTOR_BROWNOUT,
            start_time=0.0,
            duration=5.0,
            probability=1.0,
            brownout_factor=float("nan"),
        )
    )
    with pytest.raises(ValueError):
        skipped.apply_motor_brownout(10.0, 1.0)
    assert skipped.counts[FaultType.MOTOR_BROWNOUT] == 0


def test_non_finite_brownout_thrust_raises() -> None:
    injector = FaultInjector(seed=1)
    assert injector.apply_motor_brownout(10.0, 1.0) == 10.0
    with pytest.raises(ValueError):
        injector.apply_motor_brownout(float("nan"), 1.0)


def test_non_finite_gps_spoof_offset_raises_and_does_not_count() -> None:
    sure = FaultInjector(seed=1)
    sure.add_rule(
        FaultRule(
            "spoof-sure",
            FaultType.GPS_SPOOF,
            start_time=0.0,
            duration=5.0,
            probability=1.0,
            spoof_offset=Vec3(5.0, 0.0, 0.0),
        )
    )
    assert sure.apply_gps_spoof(Vec3(1.0, 2.0, 3.0), 1.0) == Vec3(6.0, 2.0, 3.0)

    skipped = FaultInjector(seed=1)
    skipped.add_rule(
        FaultRule(
            "spoof-nan",
            FaultType.GPS_SPOOF,
            start_time=0.0,
            duration=5.0,
            probability=1.0,
            spoof_offset=Vec3(float("nan"), 0.0, 0.0),
        )
    )
    with pytest.raises(ValueError):
        skipped.apply_gps_spoof(Vec3(1.0, 2.0, 3.0), 1.0)
    assert skipped.counts[FaultType.GPS_SPOOF] == 0


def test_non_finite_gps_spoof_position_raises_and_does_not_count() -> None:
    injector = FaultInjector(seed=1)
    assert injector.apply_gps_spoof(Vec3(1.0, 2.0, 3.0), 1.0) == Vec3(1.0, 2.0, 3.0)
    with pytest.raises(ValueError):
        injector.apply_gps_spoof(Vec3(float("nan"), 2.0, 3.0), 1.0)

    skipped = FaultInjector(seed=1)
    skipped.add_rule(
        FaultRule(
            "spoof-pos",
            FaultType.GPS_SPOOF,
            start_time=0.0,
            duration=5.0,
            probability=1.0,
            spoof_offset=Vec3(5.0, 0.0, 0.0),
        )
    )
    with pytest.raises(ValueError):
        skipped.apply_gps_spoof(Vec3(float("nan"), 2.0, 3.0), 1.0)
    assert skipped.counts[FaultType.GPS_SPOOF] == 0
