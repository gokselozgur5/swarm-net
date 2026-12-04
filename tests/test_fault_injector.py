"""Unit tests for swarm_net.fault_injector."""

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
