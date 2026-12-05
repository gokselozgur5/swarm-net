"""Unit tests for hex/quad rotor loss control allocation and degraded hover."""

import pytest

from swarm_net.rotor_fault import (
    AirframeKind,
    FlightControlMode,
    RotorFaultConfig,
    RotorFaultController,
    WrenchCommand,
    allocate_rotor_control,
    build_airframe_rotors,
    normalize_health_mask,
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
