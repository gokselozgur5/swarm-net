"""Unit tests for GNSS DOP geometry evaluator."""

import math
import pytest

from swarm_net.gps_dop_evaluator import SatGeometry, evaluate_dop


def test_rejects_fewer_than_four_satellites() -> None:
    sats = [SatGeometry(45.0, 0.0)] * 3
    with pytest.raises(ValueError, match="at least 4"):
        evaluate_dop(sats)


def test_rejects_non_finite_angles() -> None:
    sats = [SatGeometry(30.0, 0.0), SatGeometry(30.0, 90.0), SatGeometry(30.0, 180.0), SatGeometry(math.nan, 270.0)]
    with pytest.raises(ValueError, match="non-finite"):
        evaluate_dop(sats)


def test_rejects_singular_constellation() -> None:
    sats = [SatGeometry(45.0, 90.0)] * 4
    with pytest.raises(ValueError, match="singular"):
        evaluate_dop(sats)


def test_computes_valid_dop_hierarchy() -> None:
    sats = [
        SatGeometry(90.0, 0.0),
        SatGeometry(15.0, 0.0),
        SatGeometry(15.0, 120.0),
        SatGeometry(15.0, 240.0),
    ]
    dop = evaluate_dop(sats)
    assert dop.gdop > dop.pdop > dop.hdop
    assert math.isclose(dop.pdop ** 2, dop.hdop ** 2 + dop.vdop ** 2, rel_tol=1e-12)
