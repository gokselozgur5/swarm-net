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
