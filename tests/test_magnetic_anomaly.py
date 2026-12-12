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


def test_hysteresis_rejection_deadband_and_dwell_recovery() -> None:
    ref = MagneticReference(30000.0, 0.0, 40000.0)
    cfg = MagneticAnomalyConfig(
        norm_enter_ratio=0.10, norm_exit_ratio=0.04,
        inclination_enter_deg=10.0, inclination_exit_deg=5.0,
        severe_norm_ratio=0.40, enter_confirm_samples=3, exit_confirm_samples=3, min_reject_dwell_s=0.4,
    )
    det = MagneticAnomalyDetector(ref, cfg)
    assert not det.mag_rejected and not det.heading_fallback_active

    # Two anomalous samples below confirm_count=3 reset when a clean sample arrives.
    for _ in range(2):
        st = det.update_ned(34500.0, 0.0, 46000.0, dt_s=0.1)
        assert not st.mag_rejected and st.anomaly_count > 0
    st = det.update_ned(30000.0, 0.0, 40000.0, dt_s=0.1)
    assert not st.mag_rejected and st.anomaly_count == 0

    # Three consecutive anomalies latch rejection and fire fallback edge once.
    edges = [det.update_ned(34500.0, 0.0, 46000.0, dt_s=0.1).fallback_triggered_edge for _ in range(3)]
    assert edges == [False, False, True]
    assert det.mag_rejected and det.heading_fallback_active

    # Deadband (7% norm offset) must not clear rejection even after many samples.
    for _ in range(5):
        st = det.update_ned(32100.0, 0.0, 42800.0, dt_s=0.1)
        assert st.mag_rejected and st.recovery_count == 0 and st.heading_source == "fallback"

    # Three clean samples with total dwell < 0.4s stay rejected until dwell_s >= 0.4s.
    # Prior deadband added 0.5s, so verify dwell gating separately after reset.
    det.reset()
    assert not det.mag_rejected
    for _ in range(3):
        det.update_ned(34500.0, 0.0, 46000.0, dt_s=0.1)
    for idx in range(3):
        st = det.update_ned(30000.0, 0.0, 40000.0, dt_s=0.1)
        assert st.mag_rejected and st.recovery_count == idx + 1
    st = det.update_ned(30000.0, 0.0, 40000.0, dt_s=0.1)
    assert not st.mag_rejected and not st.heading_fallback_active and st.heading_source == "magnetometer"


def test_severe_spike_body_flight_and_reference_update() -> None:
    ref = MagneticReference(25000.0, 2000.0, 40000.0)
    cfg = MagneticAnomalyConfig(enter_confirm_samples=4, exit_confirm_samples=2, min_reject_dwell_s=0.1)
    det = MagneticAnomalyDetector(ref, cfg)

    # Severe spike (>35% norm residual) bypasses confirm count and triggers immediate fallback.
    spike = det.update_ned(50000.0, 4000.0, 80000.0, dt_s=0.05)
    assert spike.mag_rejected and spike.fallback_triggered_edge and spike.heading_fallback_active

    # Recover cleanly after dwell and exit confirm count.
    for _ in range(3):
        det.update_ned(25000.0, 2000.0, 40000.0, dt_s=0.05)
    assert not det.mag_rejected

    # Banked turn in clean field should not false-trip body-frame detector.
    for yaw in (0.0, 0.8, 1.6, 2.4):
        bx, by, bz = _ned_to_body(25000.0, 2000.0, 40000.0, 0.45, -0.2, yaw)
        assert not det.update_body(bx, by, bz, 0.45, -0.2, dt_s=0.1).mag_rejected

    # Local magnetic interference in body frame (iron structure) trips fallback.
    bx, by, bz = _ned_to_body(25000.0, 2000.0, 40000.0, 0.45, -0.2, 0.5)
    assert det.update_body(bx + 25000.0, by - 10000.0, bz + 20000.0, 0.45, -0.2, dt_s=0.1).mag_rejected

    det.reset()
    new_ref = MagneticReference(18000.0, -3000.0, -32000.0)
    det.set_reference(new_ref)
    assert not det.update_ned(18000.0, -3000.0, -32000.0, dt_s=0.1).mag_rejected
    with pytest.raises(ValueError):
        det.update_ned(18000.0, -3000.0, -32000.0, dt_s=-0.01)


def test_enter_confirm_samples_must_be_finite() -> None:
    with pytest.raises(ValueError):
        MagneticAnomalyConfig(enter_confirm_samples=float("nan"))
    cfg = MagneticAnomalyConfig(enter_confirm_samples=1)
    status = MagneticAnomalyDetector(
        MagneticReference(50000, 0, 0), cfg,
    ).update_ned(100000, 0, 0, 0.1)
    assert status.mag_rejected is True


def test_exit_confirm_samples_must_be_finite() -> None:
    with pytest.raises(ValueError):
        MagneticAnomalyConfig(exit_confirm_samples=float("nan"))
    cfg = MagneticAnomalyConfig(
        enter_confirm_samples=1, min_reject_dwell_s=0.0, exit_confirm_samples=1,
    )
    det = MagneticAnomalyDetector(MagneticReference(50000, 0, 0), cfg)
    assert det.update_ned(100000, 0, 0, 0.1).mag_rejected is True
    assert det.update_ned(50000, 0, 0, 0.1).mag_rejected is False


def test_rejects_body_field_norm_at_or_below_1e_12() -> None:
    assert body_field_norm_and_inclination(0.0, 0.0, 0.0) == (0.0, 0.0)
    with pytest.raises(ValueError, match="field norm must exceed 1e-12"):
        body_field_norm_and_inclination(0.0, 0.0, 1e-12)
    assert body_field_norm_and_inclination(0.0, 0.0, 1.000001e-12) == (1.000001e-12, 90.0)
    assert body_field_norm_and_inclination(0.0, 0.0, -1.000001e-12) == (1.000001e-12, -90.0)


def test_rejects_total_field_at_or_below_1e_12() -> None:
    assert field_norm_and_inclination(0.0, 0.0, 0.0) == (0.0, 0.0)
    with pytest.raises(ValueError, match="total field must exceed 1e-12"):
        field_norm_and_inclination(0.0, 0.0, 1e-12)
    with pytest.raises(ValueError, match="total field must exceed 1e-12"):
        field_norm_and_inclination(0.0, 0.0, -1e-12)
    assert field_norm_and_inclination(0.0, 0.0, 1.000001e-12) == (1.000001e-12, 90.0)
    assert field_norm_and_inclination(0.0, 0.0, -1.000001e-12) == (1.000001e-12, -90.0)
