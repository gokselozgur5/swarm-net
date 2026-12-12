"""Unit tests for UWB DS-TWR ranging and 3D trilateration."""

import pytest

from swarm_net.models import Vec3
from swarm_net.uwb_ranging import (
    SPEED_OF_LIGHT_MPS,
    TWRMeasurement,
    UWBConfig,
    compute_ds_twr_tof,
    estimate_distance,
    trilaterate_3d,
)


def test_ds_twr_tof_and_distance() -> None:
    tof_true = 10.0 / SPEED_OF_LIGHT_MPS
    t_reply1, t_reply2 = 500e-6, 520e-6
    t_round1 = t_reply1 + 2.0 * tof_true
    t_round2 = t_reply2 + 2.0 * tof_true
    meas = TWRMeasurement("d1", Vec3(0.0, 0.0, 0.0), t_round1, t_reply1, t_round2, t_reply2)
    assert compute_ds_twr_tof(t_round1, t_reply1, t_round2, t_reply2) == pytest.approx(tof_true, rel=1e-6)
    assert estimate_distance(meas) == pytest.approx(10.0, abs=1e-4)


def test_ds_twr_invalid_duration_and_max_range() -> None:
    with pytest.raises(ValueError):
        compute_ds_twr_tof(0.0, 0.0, 0.0, 0.0)
    meas = TWRMeasurement("d1", Vec3(0.0, 0.0, 0.0), 1e-3, 1e-6, 1e-3, 1e-6)
    assert estimate_distance(meas, UWBConfig(max_range_m=50.0)) == 50.0


def test_trilaterate_3d_exact_and_degenerate() -> None:
    true_pos = Vec3(3.0, 4.0, 5.0)
    anchor_pts = [
        Vec3(0.0, 0.0, 0.0),
        Vec3(10.0, 0.0, 0.0),
        Vec3(0.0, 10.0, 0.0),
        Vec3(0.0, 0.0, 10.0),
    ]
    anchors = [(p, p.distance_to(true_pos)) for p in anchor_pts]
    res = trilaterate_3d(anchors)
    assert res is not None
    assert res.anchors_used == 4
    assert res.position.distance_to(true_pos) < 1e-6
    assert res.residual_m < 1e-6
    assert trilaterate_3d(anchors[:3]) is None
    coplanar = [(Vec3(float(i), 0.0, 0.0), float(i + 1)) for i in range(4)]
    assert trilaterate_3d(coplanar) is None


def test_uwb_ranging_rejects_non_finite_and_negative_inputs():
    import math
    import pytest
    from swarm_net.uwb_ranging import compute_ds_twr_tof

    with pytest.raises(ValueError):
        compute_ds_twr_tof(float("nan"), 1.0, 1.0, 1.0)
    with pytest.raises(ValueError):
        compute_ds_twr_tof(1.0, -0.5, 1.0, 1.0)

    anchors = [
        (Vec3(0.0, 0.0, 0.0), 1.0),
        (Vec3(10.0, 0.0, 0.0), 1.0),
        (Vec3(0.0, 10.0, 0.0), 1.0),
        (Vec3(0.0, 0.0, 10.0), float("nan")),
    ]
    assert trilaterate_3d(anchors) is None
    anchors[3] = (Vec3(0.0, 0.0, 10.0), -1.0)
    assert trilaterate_3d(anchors) is None
    anchors[3] = (Vec3(0.0, 0.0, float("inf")), 1.0)
    assert trilaterate_3d(anchors) is None


def test_estimate_distance_rejects_non_finite_max_range() -> None:
    c = 299_792_458.0
    tof = 100.0 / c
    measurement = TWRMeasurement("a", Vec3(0.0, 0.0, 0.0), tof + 1e-6, 1e-6, tof + 1e-6, 1e-6)
    assert estimate_distance(measurement, UWBConfig(max_range_m=10.0)) == 10.0
    with pytest.raises(ValueError):
        estimate_distance(measurement, UWBConfig(max_range_m=float("nan")))


def test_estimate_distance_rejects_non_finite_speed_of_light() -> None:
    c = 299_792_458.0
    tof = 100.0 / c
    measurement = TWRMeasurement("a", Vec3(0.0, 0.0, 0.0), tof + 1e-6, 1e-6, tof + 1e-6, 1e-6)
    assert estimate_distance(measurement) == 50.00000000000001
    with pytest.raises(ValueError):
        estimate_distance(measurement, UWBConfig(speed_of_light=float("nan")))
