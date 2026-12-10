"""Unit tests for swarm_net.utm_zone_projector."""

import math
import pytest

from swarm_net.utm_zone_projector import compute_utm_zone, project_to_utm


def test_equator_central_meridian() -> None:
    """Verify projection at the equator on zone 31 central meridian."""
    proj = project_to_utm(0.0, 3.0)
    assert proj.zone == 31
    assert proj.hemisphere == "N"
    assert abs(proj.easting - 500_000.0) < 1e-6
    assert abs(proj.northing) < 1e-6
    assert abs(proj.convergence_rad) < 1e-12


def test_southern_hemisphere_and_exceptions() -> None:
    """Verify southern hemisphere offset and Norway/Svalbard zone exceptions."""
    sydney = project_to_utm(-33.8688, 151.2093)
    assert sydney.zone == 56
    assert sydney.hemisphere == "S"
    assert abs(sydney.easting - 334_369.0) < 20.0
    assert abs(sydney.northing - 6_250_948.0) < 20.0
    assert compute_utm_zone(60.0, 4.0) == 32
    assert compute_utm_zone(75.0, 15.0) == 33


@pytest.mark.parametrize(
    ("lat", "lon"),
    [
        (math.nan, 0.0),
        (0.0, math.inf),
        (84.1, 0.0),
        (-80.1, 0.0),
        (0.0, 180.1),
    ],
)
def test_invalid_coordinates(lat: float, lon: float) -> None:
    """Verify non-finite, polar, and out-of-range coordinates raise ValueError."""
    with pytest.raises(ValueError):
        project_to_utm(lat, lon)
