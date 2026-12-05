"""Unit tests for in-flight magnetic anomaly detector and heading fallback."""

import math
import pytest

from swarm_net.magnetic_anomaly import (
    MagneticAnomalyConfig, MagneticAnomalyDetector, MagneticReference,
    body_field_norm_and_inclination, detect_magnetic_anomaly,
    evaluate_field_residual, field_norm_and_inclination,
)


def _ned_to_body(n: float, e: float, d: float, roll: float, pitch: float, yaw: float) -> tuple[float, float, float]:
    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)
    x1, y1, z1 = cy * n + sy * e, -sy * n + cy * e, d
    x2, y2, z2 = cp * x1 - sp * z1, y1, sp * x1 + cp * z1
    return x2, cr * y2 + sr * z2, -sr * y2 + cr * z2


def test_config_validation_and_reference_geometry() -> None:
    MagneticAnomalyConfig()
    for bad_kw in [
        {"norm_exit_ratio": 0.15, "norm_enter_ratio": 0.12},
        {"severe_norm_ratio": 0.10, "norm_enter_ratio": 0.12},
        {"inclination_exit_deg": 12.0, "inclination_enter_deg": 12.0},
        {"inclination_enter_deg": 95.0},
        {"enter_confirm_samples": 0},
        {"min_reject_dwell_s": -0.1},
        {"norm_enter_ratio": float("nan")},
    ]:
        with pytest.raises(ValueError):
            MagneticAnomalyConfig(**bad_kw)
    with pytest.raises(ValueError):
        MagneticReference(0.0, 0.0, 0.0)
    ref = MagneticReference(25000.0, 2000.0, 40000.0)
    norm, incl = field_norm_and_inclination(25000.0, 2000.0, 40000.0)
    assert ref.total_nt == pytest.approx(norm) and ref.inclination_deg == pytest.approx(incl)
    for yaw in (0.0, 1.1, -2.3):
        bx, by, bz = _ned_to_body(25000.0, 2000.0, 40000.0, 0.35, -0.25, yaw)
        b_norm, b_incl = body_field_norm_and_inclination(bx, by, bz, 0.35, -0.25)
        assert b_norm == pytest.approx(norm, rel=1e-9)
        assert b_incl == pytest.approx(incl, abs=1e-9)


def test_residual_thresholds_and_fault_classification() -> None:
    ref = MagneticReference(30000.0, 0.0, 40000.0)  # norm=50000 nT, incl=atan2(40,30)=53.13 deg
    cfg = MagneticAnomalyConfig(norm_enter_ratio=0.10, norm_exit_ratio=0.04, inclination_enter_deg=10.0, inclination_exit_deg=5.0)
    clean = detect_magnetic_anomaly((30300.0, 0.0, 40400.0), ref, cfg)
    assert not clean.enter_triggered and clean.exit_clear and clean.reason == "ok"

    deadband = evaluate_field_residual(50000.0 * 1.07, ref.inclination_deg + 2.0, ref, cfg)
    assert not deadband.enter_triggered and not deadband.exit_clear and deadband.reason == "ok"

    norm_only = evaluate_field_residual(50000.0 * 1.15, ref.inclination_deg + 1.0, ref, cfg)
    assert norm_only.enter_triggered and not norm_only.severe_triggered and norm_only.reason == "norm_residual"

    incl_only = evaluate_field_residual(50000.0, ref.inclination_deg + 12.0, ref, cfg)
    assert incl_only.enter_triggered and incl_only.reason == "inclination_residual"

    both = evaluate_field_residual(50000.0 * 1.40, ref.inclination_deg - 15.0, ref, cfg)
    assert both.enter_triggered and both.severe_triggered and both.reason == "combined_residual"

    weak_ref = MagneticReference(1000.0, 0.0, 1000.0)
    low_guard = evaluate_field_residual(1400.0, 45.0, weak_ref, cfg)
    assert low_guard.severe_triggered and low_guard.reason == "low_reference_norm"

    for args in [(-1.0, 0.0), (50000.0, 95.0), (float("nan"), 0.0)]:
        with pytest.raises(ValueError):
            evaluate_field_residual(args[0], args[1], ref, cfg)
