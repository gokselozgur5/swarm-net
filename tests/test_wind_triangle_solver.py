"""Unit tests for the 2D aviation wind-triangle solver."""

import math
import pytest

from swarm_net.wind_triangle_solver import normalize_deg, solve_wind_triangle


@pytest.mark.parametrize("deg", [-1e-15, -1e-16, -2.8e-14, 360.0, -360.0])
def test_normalize_deg_upper_bound_is_zero(deg):
    assert normalize_deg(deg) == 0.0


@pytest.mark.parametrize("deg", [float("nan"), float("inf")])
def test_normalize_deg_rejects_non_finite(deg):
    with pytest.raises(ValueError, match="deg must be finite"):
        normalize_deg(deg)


def test_calm_and_head_tailwind():
    calm = solve_wind_triangle(100.0, 45.0, 0.0, 0.0)
    assert math.isclose(calm.wca_deg, 0.0, abs_tol=1e-9)
    assert math.isclose(calm.required_heading_deg, 45.0, abs_tol=1e-9)
    assert math.isclose(calm.groundspeed, 100.0, abs_tol=1e-9)

    head = solve_wind_triangle(100.0, 90.0, 90.0, 20.0)
    assert math.isclose(head.groundspeed, 80.0, abs_tol=1e-9)


def test_crosswind_crab_and_heading_wrap():
    sol = solve_wind_triangle(100.0, 0.0, 270.0, 50.0)
    assert math.isclose(sol.wca_deg, -30.0, abs_tol=1e-6)
    assert math.isclose(sol.required_heading_deg, 330.0, abs_tol=1e-6)
    assert math.isclose(sol.groundspeed, 100.0 * math.cos(math.radians(30.0)), abs_tol=1e-6)


@pytest.mark.parametrize(
    "args",
    [
        (float("nan"), 0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0, 0.0),
        (100.0, 0.0, 0.0, -5.0),
        (50.0, 0.0, 90.0, 50.0),
        (50.0, 0.0, 0.0, 60.0),
    ],
)
def test_rejects_invalid_and_unachievable(args):
    with pytest.raises(ValueError):
        solve_wind_triangle(*args)
