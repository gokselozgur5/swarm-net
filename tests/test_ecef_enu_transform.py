"""Unit tests for WGS84 geodetic-to-ECEF and local ENU transformations."""

import math
import pytest

from swarm_net.ecef_enu_transform import (
    EcefCoord,
    EnuCoord,
    GeodeticCoord,
    ecef_to_enu,
    ecef_to_geodetic,
    enu_to_ecef,
    geodetic_to_ecef,
)


@pytest.mark.parametrize(
    "pt",
    [
        GeodeticCoord(0.0, 0.0, 0.0),
        GeodeticCoord(41.0082, 28.9784, 120.0),
        GeodeticCoord(-33.8688, -151.2093, 50.0),
        GeodeticCoord(90.0, 0.0, 500.0),
    ],
)
def test_geodetic_ecef_roundtrip(pt: GeodeticCoord) -> None:
    ecef = geodetic_to_ecef(pt)
    back = ecef_to_geodetic(ecef)
    assert abs(back.lat_deg - pt.lat_deg) < 1e-9
    if abs(pt.lat_deg) < 89.9:
        assert abs(back.lon_deg - pt.lon_deg) < 1e-9
    assert abs(back.alt_m - pt.alt_m) < 1e-6


def test_ecef_enu_roundtrip() -> None:
    origin = GeodeticCoord(39.9208, 32.8541, 850.0)
    enu = EnuCoord(125.5, -42.3, 18.7)
    ecef = enu_to_ecef(enu, origin)
    back = ecef_to_enu(ecef, origin)
    assert abs(back.east_m - enu.east_m) < 1e-9
    assert abs(back.north_m - enu.north_m) < 1e-9
    assert abs(back.up_m - enu.up_m) < 1e-9


def test_validation_rejects_invalid_inputs() -> None:
    with pytest.raises(ValueError):
        geodetic_to_ecef(GeodeticCoord(math.nan, 0.0, 0.0))
    with pytest.raises(ValueError):
        geodetic_to_ecef(GeodeticCoord(91.0, 0.0, 0.0))
    with pytest.raises(ValueError):
        geodetic_to_ecef(GeodeticCoord(0.0, -181.0, 0.0))
    with pytest.raises(ValueError):
        ecef_to_geodetic(EcefCoord(math.inf, 0.0, 0.0))
