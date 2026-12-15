"""Unit tests for TDOA acoustic emergency beacon localizer."""

from dataclasses import replace
import math
import pytest

from swarm_net.acoustic_beacon import (
    DEFAULT_SPEED_OF_SOUND_MPS,
    AcousticObservation,
    BeaconConfig,
    _unit_delta,
    compute_localization_confidence,
    compute_range_differences,
    filter_valid_observations,
    localize_acoustic_beacon,
    speed_of_sound_at_temp,
    validate_beacon_config,
)
from swarm_net.models import Vec3


def _sim_obs(
    beacon: Vec3,
    nodes: list[tuple[str, Vec3, float]],
    c: float = DEFAULT_SPEED_OF_SOUND_MPS,
) -> list[AcousticObservation]:
    return [AcousticObservation(nid, pos, 10.0 + pos.distance_to(beacon) / c, snr_db=snr) for nid, pos, snr in nodes]


def test_config_and_sound_speed_validation() -> None:
    validate_beacon_config(BeaconConfig())
    assert 342.0 < speed_of_sound_at_temp(20.0) < 344.5
    with pytest.raises(ValueError):
        speed_of_sound_at_temp(-300.0)
    for bad in (
        BeaconConfig(speed_of_sound_mps=0.0),
        BeaconConfig(tolerance_m=-1e-3),
        BeaconConfig(damping=-0.1),
        BeaconConfig(max_iterations=0),
        BeaconConfig(residual_scale_m=math.nan),
    ):
        with pytest.raises(ValueError):
            validate_beacon_config(bad)


def test_filter_and_range_differences() -> None:
    nodes = [("n1", Vec3(0.0, 0.0, 0.0), 25.0), ("n2", Vec3(10.0, 0.0, 0.0), 1.0), ("n3", Vec3(0.0, 10.0, 0.0), 18.0)]
    valid = filter_valid_observations(_sim_obs(Vec3(3.0, 4.0, 0.0), nodes), min_snr_db=3.0)
    assert [o.node_id for o in valid] == ["n1", "n3"]
    ref, pairs = compute_range_differences(valid, DEFAULT_SPEED_OF_SOUND_MPS)
    assert ref.node_id == "n1"
    expected_dr = Vec3(0.0, 10.0, 0.0).distance_to(Vec3(3.0, 4.0, 0.0)) - 5.0
    assert math.isclose(pairs[0][1], expected_dr, abs_tol=1e-9)


def test_localize_2d_planar_interior_and_exterior() -> None:
    nodes = [
        ("n1", Vec3(0.0, 0.0, 12.0), 22.0),
        ("n2", Vec3(120.0, 0.0, 12.0), 20.0),
        ("n3", Vec3(120.0, 100.0, 12.0), 19.0),
        ("n4", Vec3(0.0, 100.0, 12.0), 21.0),
    ]
    for target in (Vec3(42.5, 63.0, 12.0), Vec3(165.0, -35.0, 12.0)):
        est = localize_acoustic_beacon(_sim_obs(target, nodes))
        assert not est.is_3d
        assert est.converged
        assert est.position.distance_to(target) < 1e-3
        assert est.residual_rms_m < 1e-4
        assert est.confidence > 0.9


def test_rejects_degenerate_geometry_and_bad_observations() -> None:
    line = _sim_obs(Vec3(10.0, 20.0, 0.0), [("a", Vec3(0.0, 0.0, 0.0), 20.0), ("b", Vec3(10.0, 0.0, 0.0), 20.0), ("c", Vec3(20.0, 0.0, 0.0), 20.0)])
    with pytest.raises(ValueError, match="collinear"):
        localize_acoustic_beacon(line)
    with pytest.raises(ValueError, match="non-finite"):
        localize_acoustic_beacon([AcousticObservation("bad", Vec3(0.0, 0.0, 0.0), math.nan)])


def test_localize_3d_volumetric_and_coplanar_rejection() -> None:
    nodes_3d = [
        ("n1", Vec3(0.0, 0.0, 10.0), 24.0),
        ("n2", Vec3(100.0, 0.0, 15.0), 22.0),
        ("n3", Vec3(20.0, 110.0, 20.0), 21.0),
        ("n4", Vec3(40.0, 30.0, 85.0), 23.0),
        ("n5", Vec3(90.0, 90.0, 55.0), 20.0),
    ]
    target = Vec3(58.0, 44.0, 28.0)
    est = localize_acoustic_beacon(_sim_obs(target, nodes_3d))
    assert est.is_3d and est.converged
    assert est.position.distance_to(target) < 1e-3
    assert est.used_observations == 5
    coplanar = _sim_obs(target, [("a", Vec3(0, 0, 5), 20), ("b", Vec3(50, 0, 5), 20), ("c", Vec3(0, 50, 5), 20), ("d", Vec3(50, 50, 5), 20)])
    with pytest.raises(ValueError, match="coplanar"):
        localize_acoustic_beacon(coplanar, force_2d=False)


def test_noise_increases_residual_and_reduces_confidence() -> None:
    nodes = [
        ("n1", Vec3(0.0, 0.0, 0.0), 24.0),
        ("n2", Vec3(100.0, 0.0, 0.0), 24.0),
        ("n3", Vec3(100.0, 100.0, 0.0), 24.0),
        ("n4", Vec3(0.0, 100.0, 0.0), 24.0),
    ]
    clean = _sim_obs(Vec3(35.0, 60.0, 0.0), nodes)
    noisy = [
        AcousticObservation(o.node_id, o.position, o.arrival_time_s + (0.008 if i % 2 == 0 else -0.008), o.snr_db)
        for i, o in enumerate(clean)
    ] + [AcousticObservation("outlier", Vec3(500.0, 500.0, 0.0), 99.0, snr_db=0.5)]
    est_clean = localize_acoustic_beacon(clean)
    est_noisy = localize_acoustic_beacon(noisy)
    assert est_noisy.used_observations == 4
    assert est_noisy.residual_rms_m > est_clean.residual_rms_m
    assert est_noisy.confidence < est_clean.confidence
    assert compute_localization_confidence(math.nan, 20.0, BeaconConfig()) == 0.0


def test_ground_beacon_under_elevated_array_3d() -> None:
    beacon = Vec3(-144.39, -17.96, 0.0)
    nodes = [
        ("n1", Vec3(-103.8, 34.6, 30.4), 20.0),
        ("n2", Vec3(-32.4, -147.6, 56.4), 20.0),
        ("n3", Vec3(-58.5, -16.7, 43.3), 20.0),
        ("n4", Vec3(161.7, -31.7, 56.7), 20.0),
        ("n5", Vec3(0.7, 12.7, 40.9), 20.0),
    ]
    est = localize_acoustic_beacon(_sim_obs(beacon, nodes))
    assert est.is_3d is True
    assert est.converged is True
    assert est.position.distance_to(beacon) < 1e-2
    assert est.residual_rms_m < 1e-3
    assert est.confidence > 0.95


def test_rejects_damping_below_solver_floor() -> None:
    beacon = Vec3(10.0, 20.0, 0.0)
    nodes = [
        ("a", Vec3(0.0, 0.0, 0.0), 20.0),
        ("b", Vec3(30.0, 0.0, 0.0), 20.0),
        ("c", Vec3(0.0, 30.0, 0.0), 20.0),
        ("d", Vec3(15.0, 5.0, 0.0), 20.0),
    ]
    obs = _sim_obs(beacon, nodes)
    default = localize_acoustic_beacon(obs, BeaconConfig())
    assert default.position.x == pytest.approx(10.00000000000017)
    assert default.position.y == pytest.approx(20.000000000000117)
    floor = localize_acoustic_beacon(obs, replace(BeaconConfig(), damping=1e-9))
    assert floor.position.x == pytest.approx(9.999999999999782)
    assert floor.position.y == pytest.approx(19.9999999999999)
    for damping in (1e-12, 0.0):
        with pytest.raises(ValueError, match="damping must be at least 1e-9"):
            localize_acoustic_beacon(obs, replace(BeaconConfig(), damping=damping))


def test_equal_weight_matches_unit_weight() -> None:
    c = 343.0
    beacon = Vec3(42.5, 63.0, 12.0)
    nodes = [
        ("n1", Vec3(0.0, 0.0, 12.0)),
        ("n2", Vec3(120.0, 0.0, 12.0)),
        ("n3", Vec3(120.0, 100.0, 12.0)),
        ("n4", Vec3(0.0, 100.0, 12.0)),
    ]

    def observations(weights: float | tuple[float, float, float, float]) -> list[AcousticObservation]:
        if isinstance(weights, float):
            w_list = (weights, weights, weights, weights)
        else:
            w_list = weights
        return [
            AcousticObservation(nid, pos, 10.0 + pos.distance_to(beacon) / c, snr_db=20.0, weight=w)
            for (nid, pos), w in zip(nodes, w_list)
        ]

    cfg = BeaconConfig(speed_of_sound_mps=c)
    est_unit = localize_acoustic_beacon(observations(1.0), cfg)
    est_lo = localize_acoustic_beacon(observations(0.1), cfg)
    assert est_lo.position.x == est_unit.position.x
    assert est_lo.position.y == est_unit.position.y
    assert est_lo.position.z == est_unit.position.z
    est_mid = localize_acoustic_beacon(observations(0.5), cfg)
    assert est_mid.position.x == est_unit.position.x
    assert est_mid.position.y == est_unit.position.y
    assert est_mid.position.z == est_unit.position.z
    est_mixed = localize_acoustic_beacon(observations((1.0, 1.0, 1.0, 0.05)), cfg)
    assert est_mixed.position.x != est_unit.position.x or est_mixed.position.y != est_unit.position.y


def test_unit_delta_rejects_separation_below_floor() -> None:
    origin = Vec3(0.0, 0.0, 0.0)
    assert _unit_delta(Vec3(0.0, 0.0, 0.0), origin) == (1e-9, 0.0, 0.0, 0.0)
    with pytest.raises(ValueError, match="separation must be at least 1e-9"):
        _unit_delta(Vec3(9.99999999999e-10, 0.0, 0.0), origin)
    assert _unit_delta(Vec3(1e-9, 0.0, 0.0), origin) == (1e-9, 1.0, 0.0, 0.0)
    assert _unit_delta(Vec3(1.000001e-9, 0.0, 0.0), origin) == (1.000001e-9, 1.0, 0.0, 0.0)

