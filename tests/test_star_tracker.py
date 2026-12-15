"""Unit tests for lost-in-space celestial star tracker and Wahba attitude solver."""

import math

import pytest

from swarm_net.star_tracker import (
    CatalogStar,
    LostInSpaceStarTracker,
    StarCatalog,
    StarObservation,
    StarTrackerConfig,
    angular_distance_rad,
    estimate_attitude_lost_in_space,
    normalize_vector,
    quaternion_to_matrix,
    radec_to_unit_vector,
    rotate_vector,
    solve_wahba_davenport,
    validate_star_tracker_config,
)


def _quat_from_axis_angle(axis: tuple[float, float, float], angle_rad: float) -> tuple[float, float, float, float]:
    ax = normalize_vector(axis)
    half = 0.5 * angle_rad
    s = math.sin(half)
    return (math.cos(half), ax[0] * s, ax[1] * s, ax[2] * s)


def test_validation_and_vector_helpers() -> None:
    validate_star_tracker_config(StarTrackerConfig())
    with pytest.raises(ValueError):
        validate_star_tracker_config(StarTrackerConfig(angle_tolerance_rad=0.0))
    with pytest.raises(ValueError):
        validate_star_tracker_config(StarTrackerConfig(min_matched_stars=2))
    with pytest.raises(ValueError):
        normalize_vector((0.0, 0.0, 0.0))
    v_eq = radec_to_unit_vector(90.0, 0.0)
    assert v_eq == pytest.approx((0.0, 1.0, 0.0), abs=1e-9)
    assert angular_distance_rad((1.0, 0.0, 0.0), v_eq) == pytest.approx(math.pi / 2.0, abs=1e-9)


def test_angular_distance_rad_rejects_non_finite_component() -> None:
    with pytest.raises(ValueError, match="vectors must be finite"):
        angular_distance_rad((float("nan"), 0.0, 0.0), (1.0, 0.0, 0.0))
    ortho = angular_distance_rad((1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
    same = angular_distance_rad((1.0, 0.0, 0.0), (1.0, 0.0, 0.0))
    assert ortho == pytest.approx(1.5707963267948966)
    assert same == 0.0


def test_equal_unit_vector_angle_is_zero() -> None:
    v = normalize_vector((0.1, 0.2, 0.3))
    assert angular_distance_rad(v, v) == 0.0
    assert angular_distance_rad((1.0, 0.0, 0.0), (0.0, 1.0, 0.0)) != 0.0


def test_antipodal_unit_vector_angle_is_pi() -> None:
    v = normalize_vector((0.1, 0.2, 0.3))
    assert angular_distance_rad(v, (-v[0], -v[1], -v[2])) == math.pi
    assert angular_distance_rad(v, v) == 0.0
    assert angular_distance_rad((1.0, 0.0, 0.0), (0.0, 1.0, 0.0)) != math.pi


def test_quaternion_to_matrix_rejects_non_finite_and_keeps_identity() -> None:
    row0 = quaternion_to_matrix((1.0, 0.0, 0.0, 0.0))[0]
    assert row0 == (1.0, 0.0, 0.0)
    with pytest.raises(ValueError):
        quaternion_to_matrix((float("nan"), 0.0, 0.0, 0.0))


def test_right_angle_quaternion_is_a_signed_permutation() -> None:
    s = math.sqrt(0.5)
    assert quaternion_to_matrix((s, s, 0.0, 0.0)) == (
        (1.0, 0.0, 0.0),
        (0.0, 0.0, -1.0),
        (0.0, 1.0, 0.0),
    )
    assert quaternion_to_matrix((s, 0.0, s, 0.0)) == (
        (0.0, 0.0, 1.0),
        (0.0, 1.0, 0.0),
        (-1.0, 0.0, 0.0),
    )
    assert quaternion_to_matrix((s, 0.0, 0.0, s)) == (
        (0.0, -1.0, 0.0),
        (1.0, 0.0, 0.0),
        (0.0, 0.0, 1.0),
    )
    assert quaternion_to_matrix((0.0, 1.0, 0.0, 0.0)) == (
        (1.0, 0.0, 0.0),
        (0.0, -1.0, 0.0),
        (0.0, 0.0, -1.0),
    )
    assert quaternion_to_matrix((0.6, 0.8, 0.0, 0.0))[1] == (
        0.0,
        -0.28000000000000025,
        -0.96,
    )


def test_rotate_vector_rejects_non_finite_and_keeps_identity() -> None:
    identity = quaternion_to_matrix((1.0, 0.0, 0.0, 0.0))
    assert rotate_vector(identity, (1.0, 0.0, 0.0)) == (1.0, 0.0, 0.0)
    with pytest.raises(ValueError):
        rotate_vector(identity, (float("nan"), 0.0, 0.0))


def test_rotate_vector_rejects_non_finite_matrix_and_keeps_identity() -> None:
    identity = quaternion_to_matrix((1.0, 0.0, 0.0, 0.0))
    assert rotate_vector(identity, (1.0, 0.0, 0.0)) == (1.0, 0.0, 0.0)
    bad = ((float("nan"), 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    with pytest.raises(ValueError):
        rotate_vector(bad, (1.0, 0.0, 0.0))


def test_davenport_wahba_recovers_arbitrary_rotation() -> None:
    q_true = _quat_from_axis_angle((1.0, -2.0, 0.5), 1.15)
    r_true = quaternion_to_matrix(q_true)
    inertial = [radec_to_unit_vector(10.0, 20.0), radec_to_unit_vector(55.0, -15.0), radec_to_unit_vector(130.0, 40.0)]
    body = [rotate_vector(r_true, r) for r in inertial]
    r_est, q_est = solve_wahba_davenport(body, inertial)
    for row_est, row_true in zip(r_est, r_true):
        assert row_est == pytest.approx(row_true, abs=1e-9)
    assert abs(sum(a * b for a, b in zip(q_est, q_true))) == pytest.approx(1.0, abs=1e-9)


def test_equal_weight_matches_unit_weight() -> None:
    q_ref = _quat_from_axis_angle((1.0, -2.0, 0.5), 1.15)
    r_true = quaternion_to_matrix(q_ref)
    inertial = [radec_to_unit_vector(10.0, 20.0), radec_to_unit_vector(55.0, -15.0), radec_to_unit_vector(130.0, 40.0)]
    body = [rotate_vector(r_true, r) for r in inertial]
    _, q_unit = solve_wahba_davenport(body, inertial)
    _, q_tenth = solve_wahba_davenport(body, inertial, (0.1, 0.1, 0.1))
    _, q_half = solve_wahba_davenport(body, inertial, (0.5, 0.5, 0.5))
    _, q_mixed = solve_wahba_davenport(body, inertial, (1.0, 1.0, 0.05))
    assert q_tenth == q_unit
    assert q_half == q_unit
    assert q_mixed != q_unit


def test_identical_pairs_keep_identity_quaternion() -> None:
    _r, q = solve_wahba_davenport([(1.0, 0.0, 0.0), (1.0, 0.0, 0.0)], [(1.0, 0.0, 0.0), (1.0, 0.0, 0.0)])
    assert q == pytest.approx((1.0, 0.0, 0.0, 0.0), abs=1e-12)


def _sample_catalog() -> StarCatalog:
    coords = [
        (101, 10.0, 12.0, 1.1),
        (102, 24.5, 19.0, 1.8),
        (103, 39.0, 7.5, 2.2),
        (104, 52.0, 29.0, 2.5),
        (105, 71.0, -8.0, 3.0),
        (106, 95.0, 41.0, 3.2),
        (107, 145.0, -25.0, 2.7),
        (108, 210.0, 55.0, 1.5),
    ]
    return StarCatalog([CatalogStar(sid, radec_to_unit_vector(ra, dec), mag) for sid, ra, dec, mag in coords])


def test_catalog_duplicate_id_and_lost_in_space_match() -> None:
    with pytest.raises(ValueError):
        StarCatalog([CatalogStar(1, (1.0, 0.0, 0.0)), CatalogStar(1, (0.0, 1.0, 0.0)), CatalogStar(2, (0.0, 0.0, 1.0))])
    catalog = _sample_catalog()
    r_true = quaternion_to_matrix(_quat_from_axis_angle((-0.4, 0.7, 0.58), 2.05))
    subset = [s for s in catalog.stars if s.star_id in (101, 102, 103, 104, 105)]
    obs = [StarObservation(rotate_vector(r_true, s.unit_vector)) for s in reversed(subset)]
    est = estimate_attitude_lost_in_space(obs, catalog)
    assert est.valid and est.reason == "ok"
    assert est.inlier_count == 5 and set(est.matched_star_ids) == {101, 102, 103, 104, 105}
    assert est.rms_error_rad < 1e-8 and est.confidence > 0.99
    for row_est, row_true in zip(est.rotation_matrix, r_true):
        assert row_est == pytest.approx(row_true, abs=1e-7)


def test_outlier_rejection_and_failure_modes() -> None:
    catalog = _sample_catalog()
    r_true = quaternion_to_matrix(_quat_from_axis_angle((0.2, 0.9, -0.35), 0.85))
    subset = [s for s in catalog.stars if s.star_id in (102, 104, 106, 108)]
    obs = [StarObservation(rotate_vector(r_true, s.unit_vector)) for s in subset]
    obs.append(StarObservation(radec_to_unit_vector(300.0, -60.0)))
    est = estimate_attitude_lost_in_space(obs, catalog)
    assert est.valid and est.inlier_count == 4 and set(est.matched_star_ids) == {102, 104, 106, 108}
    assert estimate_attitude_lost_in_space(obs[:2], catalog).reason == "insufficient_observations"
    collinear = [StarObservation((1.0, 0.0, 0.0)), StarObservation((1.0, 0.001, 0.0)), StarObservation((1.0, 0.0, 0.001))]
    assert estimate_attitude_lost_in_space(collinear, catalog).reason == "degenerate_observations"
    unknown = [StarObservation(radec_to_unit_vector(ra, 0.0)) for ra in (0.0, 15.0, 50.0)]
    assert estimate_attitude_lost_in_space(unknown, catalog).reason == "no_triangle_match"


def test_stateful_tracker_holds_last_valid_estimate() -> None:
    catalog = _sample_catalog()
    tracker = LostInSpaceStarTracker(catalog)
    assert tracker.last_estimate is None
    r_true = quaternion_to_matrix(_quat_from_axis_angle((0.0, 0.0, 1.0), 0.7))
    obs = [StarObservation(rotate_vector(r_true, s.unit_vector)) for s in catalog.stars[:4]]
    first = tracker.update(obs)
    assert first.valid and tracker.last_estimate is first
    failed = tracker.update(obs[:1])
    assert not failed.valid and tracker.last_estimate is first


def test_config_rejects_non_finite_max_rms_error_rad() -> None:
    catalog = _sample_catalog()
    for bad_rms in (float("nan"), float("inf"), float("-inf")):
        cfg = StarTrackerConfig(max_rms_error_rad=bad_rms)
        with pytest.raises(ValueError, match="max_rms_error_rad"):
            LostInSpaceStarTracker(catalog, cfg)
