"""Unit tests for RF first Fresnel zone radius and clearance margin calculator."""

import math
import pytest

from swarm_net.rf_fresnel_clearance import FresnelConfig, compute_fresnel_clearance


def test_fresnel_midpoint_clearance_pass_and_fail() -> None:
    cfg = FresnelConfig(
        frequency_hz=2.4e9,
        d1_m=1_000.0,
        d2_m=1_000.0,
        obstacle_clearance_m=10.0,
    )
    res = compute_fresnel_clearance(cfg)
    assert math.isclose(res.radius_m, 7.903, abs_tol=0.01)
    assert math.isclose(res.earth_bulge_m, 0.05886, abs_tol=0.001)
    assert res.has_60pct_clearance is True

    blocked = FresnelConfig(
        frequency_hz=2.4e9,
        d1_m=1_000.0,
        d2_m=1_000.0,
        obstacle_clearance_m=4.0,
    )
    assert compute_fresnel_clearance(blocked).has_60pct_clearance is False


@pytest.mark.parametrize(
    "kwargs",
    [
        {"frequency_hz": 0.0, "d1_m": 100.0, "d2_m": 100.0, "obstacle_clearance_m": 5.0},
        {"frequency_hz": 2.4e9, "d1_m": math.nan, "d2_m": 100.0, "obstacle_clearance_m": 5.0},
        {"frequency_hz": 2.4e9, "d1_m": 100.0, "d2_m": 100.0, "obstacle_clearance_m": math.inf},
        {"frequency_hz": 2.4e9, "d1_m": 100.0, "d2_m": 100.0, "obstacle_clearance_m": 5.0, "k_factor": -1.0},
    ],
)
def test_fresnel_rejects_invalid_inputs(kwargs: dict) -> None:
    with pytest.raises(ValueError):
        compute_fresnel_clearance(FresnelConfig(**kwargs))
