"""Unit tests for glide_slope_cone."""

import math
import pytest

from swarm_net.glide_slope_cone import GlideSlopeConfig, evaluate_glide_cone


def test_zero_wind_glide_range_and_margin() -> None:
    cfg = GlideSlopeConfig(ld_ratio=10.0, airspeed_mps=20.0, headwind_mps=0.0)
    res = evaluate_glide_cone(cfg, altitude_m=100.0, target_distance_m=800.0)
    assert math.isclose(res.glide_range_m, 1000.0, rel_tol=1e-6)
    assert math.isclose(res.required_altitude_m, 80.0, rel_tol=1e-6)
    assert math.isclose(res.arrival_margin_m, 20.0, rel_tol=1e-6)
    assert res.reachable is True


def test_headwind_and_tailwind_adjustment() -> None:
    head = GlideSlopeConfig(ld_ratio=10.0, airspeed_mps=20.0, headwind_mps=5.0)
    res_h = evaluate_glide_cone(head, altitude_m=100.0, target_distance_m=800.0)
    assert math.isclose(res_h.glide_range_m, 750.0, rel_tol=1e-6)
    assert res_h.reachable is False

    tail = GlideSlopeConfig(ld_ratio=10.0, airspeed_mps=20.0, headwind_mps=-5.0)
    res_t = evaluate_glide_cone(tail, altitude_m=100.0, target_distance_m=800.0)
    assert math.isclose(res_t.glide_range_m, 1250.0, rel_tol=1e-6)
    assert res_t.reachable is True


def test_invalid_inputs_raise_value_error() -> None:
    with pytest.raises(ValueError, match="ld_ratio"):
        evaluate_glide_cone(GlideSlopeConfig(0.0, 20.0), 100.0, 500.0)
    with pytest.raises(ValueError, match="altitude_m"):
        evaluate_glide_cone(GlideSlopeConfig(10.0, 20.0), math.nan, 500.0)
