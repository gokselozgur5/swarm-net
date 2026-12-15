"""Unit tests for RSSI-based RF jammer emitter localization."""

import math
import pytest

from swarm_net.jammer_loc import (
    RssiMeasurement,
    estimate_distance_from_rssi,
    localize_jammer,
)


def _synth_rssi(x: float, y: float, jx: float, jy: float, p0: float = -30.0, n: float = 2.5) -> float:
    dist = max(0.1, math.hypot(x - jx, y - jy))
    return p0 - 10.0 * n * math.log10(dist)


def test_estimate_distance_from_rssi() -> None:
    assert math.isclose(estimate_distance_from_rssi(-30.0, -30.0, 2.5), 1.0, rel_tol=1e-6)
    assert math.isclose(estimate_distance_from_rssi(-55.0, -30.0, 2.5), 10.0, rel_tol=1e-6)
    with pytest.raises(ValueError):
        estimate_distance_from_rssi(-40.0, path_loss_exponent=0.0)


def test_localize_jammer_noiseless() -> None:
    jx, jy = 42.5, -18.0
    nodes = [(0.0, 0.0), (100.0, 0.0), (0.0, 100.0), (80.0, 80.0)]
    meas = [RssiMeasurement(x, y, _synth_rssi(x, y, jx, jy)) for x, y in nodes]
    ex, ey = localize_jammer(meas)
    assert math.hypot(ex - jx, ey - jy) < 1e-4


def test_localize_jammer_edge_cases() -> None:
    with pytest.raises(ValueError):
        localize_jammer([RssiMeasurement(0.0, 0.0, -40.0), RssiMeasurement(10.0, 0.0, -45.0)])
    collinear = [
        RssiMeasurement(0.0, 0.0, -40.0),
        RssiMeasurement(10.0, 0.0, -45.0),
        RssiMeasurement(20.0, 0.0, -50.0),
    ]
    with pytest.raises(ValueError):
        localize_jammer(collinear)


def test_localize_jammer_ignores_zero_weight_outlier_any_order() -> None:
    jx, jy = 40.0, 30.0
    nodes = [(0.0, 0.0), (100.0, 0.0), (0.0, 100.0), (100.0, 100.0)]
    good = [RssiMeasurement(x, y, _synth_rssi(x, y, jx, jy)) for x, y in nodes]
    outlier = RssiMeasurement(20.0, 80.0, -95.0, weight=0.0)
    est_last = localize_jammer([*good, outlier])
    est_first = localize_jammer([outlier, *good])
    assert math.hypot(est_last[0] - jx, est_last[1] - jy) < 1e-4
    assert math.hypot(est_first[0] - jx, est_first[1] - jy) < 1e-4
    assert math.isclose(est_first[0], est_last[0], abs_tol=1e-6)
    assert math.isclose(est_first[1], est_last[1], abs_tol=1e-6)


def test_equal_weight_matches_unit_weight() -> None:
    jx, jy = 42.5, -18.0
    nodes = [(0.0, 0.0), (100.0, 0.0), (0.0, 100.0), (80.0, 80.0)]
    unit_meas = [RssiMeasurement(x, y, _synth_rssi(x, y, jx, jy)) for x, y in nodes]
    unit_x, unit_y = localize_jammer(unit_meas)
    w01_meas = [RssiMeasurement(x, y, _synth_rssi(x, y, jx, jy), weight=0.1) for x, y in nodes]
    assert localize_jammer(w01_meas) == (unit_x, unit_y)
    w05_meas = [RssiMeasurement(x, y, _synth_rssi(x, y, jx, jy), weight=0.5) for x, y in nodes]
    assert localize_jammer(w05_meas) == (unit_x, unit_y)
    mixed_weights = (1.0, 1.0, 1.0, 0.05)
    mixed_meas = [
        RssiMeasurement(x, y, _synth_rssi(x, y, jx, jy), weight=w)
        for (x, y), w in zip(nodes, mixed_weights)
    ]
    mixed_x, mixed_y = localize_jammer(mixed_meas)
    assert mixed_x != unit_x or mixed_y != unit_y


def test_localize_jammer_rejects_non_finite_and_negative_weight() -> None:
    base = [
        RssiMeasurement(0.0, 0.0, -40.0),
        RssiMeasurement(100.0, 0.0, -45.0),
        RssiMeasurement(0.0, 100.0, -50.0),
    ]
    with pytest.raises(ValueError):
        localize_jammer([RssiMeasurement(0.0, 0.0, math.nan), *base[1:]])
    with pytest.raises(ValueError):
        localize_jammer([RssiMeasurement(0.0, 0.0, -40.0, weight=math.inf), *base[1:]])
    with pytest.raises(ValueError):
        localize_jammer([RssiMeasurement(0.0, 0.0, -40.0, weight=-1.0), *base[1:]])
