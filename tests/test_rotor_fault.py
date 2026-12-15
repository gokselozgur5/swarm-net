"""Unit tests for hex/quad rotor loss control allocation and degraded hover."""

import pytest

from swarm_net.rotor_fault import (
    AirframeKind,
    FlightControlMode,
    RotorFaultConfig,
    RotorFaultController,
    RotorSpec,
    WrenchCommand,
    allocate_rotor_control,
    build_airframe_rotors,
    normalize_health_mask,
    solve_bounded_allocation,
    validate_rotor_fault_config,
)


def test_config_geometry_and_health_mask_validation() -> None:
    validate_rotor_fault_config(RotorFaultConfig())
    with pytest.raises(ValueError):
        validate_rotor_fault_config(RotorFaultConfig(yaw_torque_per_newton=0.0))
    with pytest.raises(ValueError):
        validate_rotor_fault_config(RotorFaultConfig(active_health_threshold=0.98, nominal_health_threshold=0.95))
    with pytest.raises(ValueError):
        validate_rotor_fault_config(RotorFaultConfig(spin_descent_thrust_ratio=1.0))
    quad = build_airframe_rotors(AirframeKind.QUAD_X, arm_length_m=0.25, max_thrust_n=12.0)
    hex_r = build_airframe_rotors(AirframeKind.HEX_X, arm_length_m=0.30, max_thrust_n=10.0)
    assert len(quad) == 4 and sum(r.spin_dir for r in quad) == 0
    assert len(hex_r) == 6 and sum(r.spin_dir for r in hex_r) == 0
    assert sum(r.x_m for r in hex_r) == pytest.approx(0.0, abs=1e-9)
    assert normalize_health_mask(quad, None) == (1.0, 1.0, 1.0, 1.0)
    with pytest.raises(ValueError):
        normalize_health_mask(quad, [1.0, 1.0])
    with pytest.raises(ValueError):
        normalize_health_mask(quad, [1.2, 1.0, 1.0, 1.0])


def test_hex_nominal_and_single_rotor_loss_degraded_hover() -> None:
    hex_r = build_airframe_rotors(AirframeKind.HEX_X, arm_length_m=0.35, max_thrust_n=12.0)
    hover = WrenchCommand(thrust_n=24.0)
    nom = allocate_rotor_control(hex_r, None, hover)
    assert nom.mode == FlightControlMode.NOMINAL_HOVER
    assert nom.yaw_authority_lost is False
    assert all(t == pytest.approx(4.0, abs=1e-6) for t in nom.allocation.rotor_thrusts_n)
    deg = allocate_rotor_control(hex_r, [0.0, 1.0, 1.0, 1.0, 1.0, 1.0], hover)
    assert deg.mode == FlightControlMode.DEGRADED_HOVER
    assert deg.healthy_rotor_count == 5
    assert deg.allocation.rotor_thrusts_n[0] == pytest.approx(0.0)
    assert abs(deg.allocation.thrust_error_n) < 1e-6
    assert abs(deg.allocation.roll_error_nm) < 1e-6
    assert abs(deg.allocation.pitch_error_nm) < 1e-6
    assert abs(deg.allocation.yaw_error_nm) < 1e-6


def test_hex_partial_brownout_respects_derated_ceiling() -> None:
    hex_r = build_airframe_rotors(AirframeKind.HEX_PLUS, arm_length_m=0.30, max_thrust_n=10.0)
    cmd = WrenchCommand(thrust_n=36.0)
    dec = allocate_rotor_control(hex_r, [0.3, 1.0, 1.0, 1.0, 1.0, 1.0], cmd)
    assert dec.mode == FlightControlMode.DEGRADED_HOVER
    assert dec.allocation.rotor_thrusts_n[0] <= 3.0 + 1e-6
    assert 0 in dec.allocation.saturated_rotors
    assert abs(dec.allocation.thrust_error_n) < 1e-6
    assert abs(dec.allocation.yaw_error_nm) < 1e-6


def test_quad_single_rotor_loss_triggers_controlled_spin_descent() -> None:
    quad = build_airframe_rotors(AirframeKind.QUAD_X, arm_length_m=0.25, max_thrust_n=14.0)
    hover = WrenchCommand(thrust_n=20.0)
    dec = allocate_rotor_control(quad, [0.0, 1.0, 1.0, 1.0], hover)
    assert dec.mode == FlightControlMode.CONTROLLED_SPIN_DESCENT
    assert dec.yaw_authority_lost is True
    assert dec.allocation.rotor_thrusts_n[0] == pytest.approx(0.0)
    assert dec.allocation.rotor_thrusts_n[2] == pytest.approx(0.0, abs=1e-6)
    assert abs(dec.allocation.roll_error_nm) < 1e-6
    assert abs(dec.allocation.pitch_error_nm) < 1e-6
    assert abs(dec.allocation.achieved_wrench.yaw_nm) > 0.2
    cutoff = allocate_rotor_control(quad, [0.0, 0.0, 1.0, 1.0], hover)
    assert cutoff.mode == FlightControlMode.EMERGENCY_CUTOFF
    assert all(t == pytest.approx(0.0) for t in cutoff.allocation.rotor_thrusts_n)


def test_rotor_fault_controller_latch_reset_and_monotonic_time() -> None:
    quad = build_airframe_rotors(AirframeKind.QUAD_X, arm_length_m=0.25, max_thrust_n=14.0)
    cfg = RotorFaultConfig(latch_confirm_steps=2)
    ctrl = RotorFaultController(quad, cfg)
    hover = WrenchCommand(thrust_n=20.0)
    r1 = ctrl.step([0.0, 1.0, 1.0, 1.0], hover, 1.0)
    assert r1.descent_streak == 1 and r1.spin_descent_latched is False
    r2 = ctrl.step([0.0, 1.0, 1.0, 1.0], hover, 2.0)
    assert r2.descent_streak == 2 and r2.spin_descent_latched is True
    r3 = ctrl.step([1.0, 1.0, 1.0, 1.0], hover, 3.0)
    assert r3.spin_descent_latched is True
    assert r3.decision.mode == FlightControlMode.CONTROLLED_SPIN_DESCENT
    ctrl.reset()
    r4 = ctrl.step([1.0, 1.0, 1.0, 1.0], hover, 4.0)
    assert r4.spin_descent_latched is False and r4.decision.mode == FlightControlMode.NOMINAL_HOVER
    with pytest.raises(ValueError):
        ctrl.step([1.0, 1.0, 1.0, 1.0], hover, 4.0)


def test_rotor_fault_controller_rejected_step_does_not_record_timestamp() -> None:
    quad = build_airframe_rotors(AirframeKind.QUAD_X, arm_length_m=0.25, max_thrust_n=14.0)
    ctrl = RotorFaultController(quad)
    hover = WrenchCommand(thrust_n=20.0)
    with pytest.raises(ValueError):
        ctrl.step([1.0, 1.0, 1.0], hover, 1.0)
    r1 = ctrl.step([1.0, 1.0, 1.0, 1.0], hover, 1.0)
    assert r1.decision.mode == FlightControlMode.NOMINAL_HOVER
    with pytest.raises(ValueError):
        ctrl.step([1.0, 1.0, 1.0, 1.0], WrenchCommand(thrust_n=float("nan")), 100.0)
    r2 = ctrl.step([1.0, 1.0, 1.0, 1.0], hover, 2.0)
    assert r2.decision.mode == FlightControlMode.NOMINAL_HOVER
    with pytest.raises(ValueError):
        ctrl.step([1.5, 1.0, 1.0, 1.0], hover, 50.0)
    r3 = ctrl.step([1.0, 1.0, 1.0, 1.0], hover, 3.0)
    assert r3.decision.mode == FlightControlMode.NOMINAL_HOVER


def test_healthy_airframe_saturates_without_mode_change() -> None:
    rotors = build_airframe_rotors(AirframeKind.HEX_X, arm_length_m=0.30, max_thrust_n=10.0)
    mask = [1.0] * 6
    for cmd in (WrenchCommand(24.0, 0.0, 0.0, 2.0), WrenchCommand(80.0, 0.0, 0.0, 0.0)):
        dec = allocate_rotor_control(rotors, mask, cmd)
        assert dec.mode == FlightControlMode.NOMINAL_HOVER
        assert not dec.yaw_authority_lost
    ctrl = RotorFaultController(rotors)
    ctrl.step(mask, WrenchCommand(24.0, 0.0, 0.0, 2.0), 1.0)
    r2 = ctrl.step(mask, WrenchCommand(80.0, 0.0, 0.0, 0.0), 2.0)
    assert not r2.spin_descent_latched
    r3 = ctrl.step(mask, WrenchCommand(24.0, 0.0, 0.0, 0.0), 3.0)
    assert r3.decision.mode == FlightControlMode.NOMINAL_HOVER


def test_healthy_quad_prioritizes_attitude_over_yaw_and_never_latches_on_saturation() -> None:
    quad = build_airframe_rotors(AirframeKind.QUAD_X, max_thrust_n=12.0)
    cfg = RotorFaultConfig()
    for cmd in (
        WrenchCommand(57.0, 0.0, 0.0, 0.0),
        WrenchCommand(50.0, 0.0, 0.0, 0.0),
        WrenchCommand(48.26, 0.0, 0.0, 0.0),
        WrenchCommand(20.0, 0.0, 0.0, 1.1),
        WrenchCommand(20.0, 4.0, 0.0, 0.0),
    ):
        dec = allocate_rotor_control(quad, None, cmd, cfg)
        assert dec.mode == FlightControlMode.NOMINAL_HOVER
        assert not dec.yaw_authority_lost
        assert sum(dec.allocation.rotor_thrusts_n) > 0.0
    prio = allocate_rotor_control(quad, None, WrenchCommand(20.0, 2.0, 0.0, 5.0), cfg)
    assert prio.mode == FlightControlMode.NOMINAL_HOVER
    assert abs(prio.allocation.thrust_error_n) <= cfg.thrust_tolerance_n
    assert abs(prio.allocation.roll_error_nm) <= cfg.moment_tolerance_nm
    assert abs(prio.allocation.pitch_error_nm) <= cfg.moment_tolerance_nm
    ctrl = RotorFaultController(quad, cfg)
    ctrl.step(None, WrenchCommand(60.0, 0.0, 0.0, 0.0), 1.0)
    r2 = ctrl.step(None, WrenchCommand(60.0, 0.0, 0.0, 0.0), 2.0)
    assert r2.descent_streak == 0 and not r2.spin_descent_latched
    r3 = ctrl.step([1.0, 1.0, 1.0, 1.0], WrenchCommand(20.0, 0.0, 0.0, 0.0), 3.0)
    assert r3.decision.mode == FlightControlMode.NOMINAL_HOVER
    assert all(t == pytest.approx(5.0, abs=1e-4) for t in r3.decision.allocation.rotor_thrusts_n)


def test_solve_bounded_allocation_rejects_near_bound_residual() -> None:
    rots = tuple(RotorSpec(i, 0.0, 0.0, 1, 1.0) for i in range(3))
    below = solve_bounded_allocation(rots, None, WrenchCommand(3.0), include_yaw=False).rotor_thrusts_n
    assert below == (0.9999999996666666, 0.9999999996666666, 0.9999999996666666)
    with pytest.raises(ValueError, match="bound residual must exceed 1e-9"):
        solve_bounded_allocation(rots, None, WrenchCommand(3.000000004), include_yaw=False)
    at_hi = solve_bounded_allocation(
        rots, None, WrenchCommand(3.0000000040000003), include_yaw=False
    ).rotor_thrusts_n
    assert at_hi == (1.0, 1.0, 1.0)
    saturated = solve_bounded_allocation(rots, None, WrenchCommand(3.000003), include_yaw=False).rotor_thrusts_n
    assert saturated == (1.0, 1.0, 1.0)


def test_solve_bounded_allocation_rejects_rotor_thrust_span_at_or_below_eps() -> None:
    def thrusts(mx: float, health: tuple[float, ...] | None = None) -> tuple[float, ...]:
        rots = (
            RotorSpec(0, 0.0, 0.0, 1, 10.0),
            RotorSpec(1, 0.0, 0.0, 1, 10.0),
            RotorSpec(2, 0.0, 0.0, 1, mx),
        )
        return solve_bounded_allocation(rots, health, WrenchCommand(1.0), include_yaw=False).rotor_thrusts_n

    assert thrusts(10.0, (1, 1, 0)) == (0.49999999975, 0.49999999975, 0.0)
    with pytest.raises(ValueError, match="thrust span must exceed 1e-12"):
        thrusts(1e-12)
    assert thrusts(1.0000000000001e-12) == (0.4999999997495, 0.4999999997495, 1.0000000000001e-12)
    assert thrusts(1.000001e-12) == (0.4999999997495, 0.4999999997495, 1.000001e-12)



