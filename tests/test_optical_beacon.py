"""Tests for IR/visible optical strobe decoding and bearing triangulation."""

from dataclasses import replace
import math
import pytest

from swarm_net.models import Vec3
from swarm_net.optical_beacon import (
    BearingObservation,
    OpticalBeaconTracker,
    StrobeConfig,
    StrobePulse,
    _binarize_samples,
    TriangulationConfig,
    bearing_to_unit_vector,
    decode_strobe_stream,
    encode_strobe_samples,
    triangulate_bearings,
    validate_bearing_observation,
)


def test_strobe_rejects_phase_at_or_below_one_nanosecond() -> None:
    cfg = StrobeConfig()
    t0, _, bits = _binarize_samples(
        [StrobePulse(0.0, 0.0), StrobePulse(0.0, 1.0)], cfg
    )
    assert t0 == 0.0 and bits == [1]
    with pytest.raises(ValueError, match="phase must exceed 1e-9"):
        _binarize_samples([StrobePulse(0.0, 0.0), StrobePulse(2e-9, 1.0)], cfg)
    t0, _, bits = _binarize_samples(
        [StrobePulse(0.0, 0.0), StrobePulse(2.000002e-9, 1.0)], cfg
    )
    assert t0 == -0.019999998999999002 and bits == [0, 1]
    t0, _, bits = _binarize_samples(
        [StrobePulse(0.0, 0.0), StrobePulse(2e-8, 1.0)], cfg
    )
    assert t0 == -0.01999999 and bits == [0, 1]


def test_config_validation() -> None:
    with pytest.raises(ValueError):
        decode_strobe_stream([StrobePulse(0.0, 1.0)], StrobeConfig(bit_period_s=0.0))
    with pytest.raises(ValueError):
        decode_strobe_stream([StrobePulse(0.0, 1.0)], StrobeConfig(id_bits=0))
    with pytest.raises(ValueError):
        triangulate_bearings([], TriangulationConfig(min_cross_sin=1.0))


def test_bearing_to_unit_vector_rejects_elevation_inside_half_pi_slop() -> None:
    half = 0.5 * math.pi  # 1.5707963267948966
    limit = half + 1e-9  # 1.5707963277948966
    next_el = math.nextafter(limit, 3.0)  # 1.5707963277948969

    assert bearing_to_unit_vector(0.0, 0.0) == Vec3(x=1.0, y=0.0, z=0.0)
    assert bearing_to_unit_vector(0.0, half) == Vec3(x=6.123233995736766e-17, y=0.0, z=1.0)
    with pytest.raises(ValueError, match="elevation_rad must not pass pi/2"):
        bearing_to_unit_vector(0.0, limit)
    with pytest.raises(ValueError, match=r"elevation_rad must lie within \[-pi/2, pi/2\]"):
        bearing_to_unit_vector(0.0, next_el)


def test_validate_bearing_observation_rejects_elevation_inside_half_pi_slop() -> None:
    half = 0.5 * math.pi
    limit = half + 1e-9
    next_el = math.nextafter(limit, 3.0)

    def obs(el: float) -> BearingObservation:
        return BearingObservation("cam", Vec3(0.0, 0.0, 0.0), 0.0, el, 1.0)

    validate_bearing_observation(obs(0.0))
    validate_bearing_observation(obs(half))
    with pytest.raises(
        ValueError,
        match="bearing observation from 'cam' elevation must not pass pi/2",
    ):
        validate_bearing_observation(obs(limit))
    with pytest.raises(
        ValueError,
        match="bearing observation from 'cam' elevation out of range",
    ):
        validate_bearing_observation(obs(next_el))


def test_strobe_encode_decode_ir_and_visible() -> None:
    cfg = StrobeConfig(bit_period_s=0.02, id_bits=8, parity_bit=True)
    ir_stream = encode_strobe_samples(0x5A, sample_rate_hz=200.0, config=cfg, band="ir")
    vis_stream = encode_strobe_samples(42, sample_rate_hz=200.0, config=cfg, band="visible", start_s=1.0)
    ir_frames = decode_strobe_stream(ir_stream, cfg)
    vis_frames = decode_strobe_stream(vis_stream, cfg)
    assert len(ir_frames) == 1 and ir_frames[0].beacon_id == 0x5A
    assert ir_frames[0].band == "ir" and ir_frames[0].parity_valid is True
    assert len(vis_frames) == 1 and vis_frames[0].beacon_id == 42
    assert vis_frames[0].band == "visible" and vis_frames[0].parity_valid is True


def test_strobe_parity_corruption_and_low_contrast() -> None:
    cfg = StrobeConfig(bit_period_s=0.02, id_bits=8, parity_bit=True, min_contrast=2.0)
    stream = encode_strobe_samples(0x3C, sample_rate_hz=50.0, config=cfg)
    last = stream[-1]
    stream[-1] = StrobePulse(last.timestamp_s, 0.05 if last.intensity > 0.5 else 1.0, last.band)
    assert decode_strobe_stream(stream, cfg)[0].parity_valid is False
    assert decode_strobe_stream(stream, cfg, require_valid_parity=True) == []
    flat = [StrobePulse(i * 0.02, 0.50 + 0.01 * (i % 2)) for i in range(20)]
    assert decode_strobe_stream(flat, cfg) == []


def _bearing_to(observer: Vec3, target: Vec3) -> tuple[float, float]:
    dx, dy, dz = target.x - observer.x, target.y - observer.y, target.z - observer.z
    horiz = math.hypot(dx, dy)
    return math.atan2(dy, dx), math.atan2(dz, horiz)


def test_triangulate_2d_exact_and_weighted() -> None:
    target = Vec3(30.0, 40.0, 12.0)
    obs_positions = [Vec3(0.0, 0.0, 12.0), Vec3(60.0, 0.0, 12.0), Vec3(10.0, 70.0, 12.0)]
    observations = []
    for idx, pos in enumerate(obs_positions):
        az, _ = _bearing_to(pos, target)
        observations.append(BearingObservation(f"uav-{idx}", pos, az, beacon_id=7))
    est = triangulate_bearings(observations)
    assert est.is_3d is False
    assert est.beacon_id == 7
    assert est.position.distance_to(target) < 1e-6
    assert est.confidence > 0.7
    noisy_az, _ = _bearing_to(Vec3(50.0, 60.0, 12.0), target)
    noisy = observations + [BearingObservation("noisy", Vec3(50.0, 60.0, 12.0), noisy_az + 0.3, confidence=0.05, beacon_id=7)]
    est_w = triangulate_bearings(noisy)
    assert est_w.position.distance_to(target) < 1.5


def test_triangulate_3d_oblique_rays() -> None:
    unit = bearing_to_unit_vector(0.0, math.radians(30.0))
    assert math.isclose(unit.z, 0.5, rel_tol=1e-6)
    target = Vec3(25.0, -15.0, 60.0)
    positions = [Vec3(0.0, 0.0, 10.0), Vec3(50.0, 0.0, 20.0), Vec3(20.0, 30.0, 15.0)]
    obs = [
        BearingObservation(f"drone-{i}", p, *_bearing_to(p, target), beacon_id=11)
        for i, p in enumerate(positions)
    ]
    est = triangulate_bearings(obs)
    assert est.is_3d is True
    assert est.position.distance_to(target) < 1e-6
    assert est.angular_rms_rad < 1e-6


def test_triangulation_rejects_parallel_and_backward_rays() -> None:
    parallel = [
        BearingObservation("a", Vec3(0.0, 0.0, 0.0), 0.0),
        BearingObservation("b", Vec3(0.0, 10.0, 0.0), 0.01),
    ]
    with pytest.raises(ValueError, match="parallel"):
        triangulate_bearings(parallel)
    backward = [
        BearingObservation("a", Vec3(0.0, 0.0, 0.0), math.radians(-135.0)),
        BearingObservation("b", Vec3(10.0, 0.0, 0.0), math.radians(-45.0)),
    ]
    with pytest.raises(ValueError, match="cheirality"):
        triangulate_bearings(backward)


def test_optical_beacon_tracker_end_to_end() -> None:
    tracker = OpticalBeaconTracker()
    beacon_a, beacon_b = Vec3(40.0, 50.0, 5.0), Vec3(-20.0, 35.0, 15.0)
    observers = [Vec3(0.0, 0.0, 20.0), Vec3(80.0, 0.0, 25.0), Vec3(20.0, 90.0, 30.0)]
    for idx, pos in enumerate(observers):
        az_a, el_a = _bearing_to(pos, beacon_a)
        samples_a = encode_strobe_samples(17, 100.0, tracker.strobe_config, band="ir")
        frames_a = tracker.ingest_strobe(f"d-{idx}", pos, az_a, samples_a, elevation_rad=el_a)
        assert [f.beacon_id for f in frames_a] == [17]
        if idx < 2:
            az_b, el_b = _bearing_to(pos, beacon_b)
            samples_b = encode_strobe_samples(99, 100.0, tracker.strobe_config, band="visible")
            tracker.ingest_strobe(f"d-{idx}", pos, az_b, samples_b, elevation_rad=el_b)
    results = tracker.localize_all()
    assert set(results.keys()) == {17, 99}
    assert results[17].position.distance_to(beacon_a) < 1e-6
    assert results[99].position.distance_to(beacon_b) < 1e-6


def test_localize_all_skips_ill_conditioned_beacons() -> None:
    tracker = OpticalBeaconTracker()
    target = Vec3(50.0, 50.0, 0.0)
    pos_a, pos_b = Vec3(0.0, 0.0, 0.0), Vec3(100.0, 0.0, 0.0)
    tracker.add_bearing(BearingObservation("a", pos_a, *_bearing_to(pos_a, target), beacon_id=7))
    tracker.add_bearing(BearingObservation("b", pos_b, *_bearing_to(pos_b, target), beacon_id=7))
    # Repro 1: duplicate observer position (baseline below min_baseline_m)
    tracker.add_bearing(BearingObservation("a", pos_a, 0.5, beacon_id=9))
    tracker.add_bearing(BearingObservation("a", pos_a, 0.6, beacon_id=9))
    # Repro 2: nearly parallel rays from separated observers
    tracker.add_bearing(BearingObservation("a", Vec3(0.0, 0.0, 0.0), 0.0, beacon_id=10))
    tracker.add_bearing(BearingObservation("b", Vec3(0.0, 10.0, 0.0), 0.0, beacon_id=10))

    results = tracker.localize_all()
    assert set(results.keys()) == {7}
    assert results[7].position.distance_to(target) < 1e-6


def test_tracker_bounds_bearing_window_and_recovers_after_beacon_moves() -> None:
    tracker = OpticalBeaconTracker()
    obs_a, obs_b = Vec3(0.0, -50.0, 20.0), Vec3(0.0, 50.0, 20.0)
    old_pos, new_pos = Vec3(100.0, 0.0, 20.0), Vec3(-100.0, 0.0, 20.0)
    for idx, pos in enumerate((obs_a, obs_b)):
        tracker.add_bearing(BearingObservation(f"uav-{idx}", pos, *_bearing_to(pos, old_pos), beacon_id=5))
    for _ in range(50):
        for idx, pos in enumerate((obs_a, obs_b)):
            tracker.add_bearing(BearingObservation(f"uav-{idx}", pos, *_bearing_to(pos, new_pos), beacon_id=5))
    est = tracker.localize_beacon(5)
    assert est.position.distance_to(new_pos) < 1e-6
    assert est.used_observations <= 32
    tracker.clear(5)
    with pytest.raises(ValueError, match="at least 2"):
        tracker.localize_beacon(5)


def test_strobe_mid_frame_and_half_bit_offset_sync() -> None:
    cfg = StrobeConfig()
    # Mid-frame capture of ID 10 repeated back-to-back (1 sample/bit)
    spb_rate = 1.0 / cfg.bit_period_s
    single = encode_strobe_samples(10, spb_rate, cfg)
    frame_dur = len(single) * cfg.bit_period_s
    stream = [
        p
        for rep in range(5)
        for p in encode_strobe_samples(10, spb_rate, cfg, start_s=rep * frame_dur)
    ]
    mid_frames = decode_strobe_stream(stream[8:], cfg, require_valid_parity=True)
    assert len(mid_frames) >= 3
    assert all(f.beacon_id == 10 and f.parity_valid for f in mid_frames)

    # Half-bit offset (5 of 10 samples into a bit) recovers timing from edges
    dense = encode_strobe_samples(42, 10.0 / cfg.bit_period_s, cfg)
    dense_dur = len(dense) * (cfg.bit_period_s / 10.0)
    dense_rep = dense + encode_strobe_samples(42, 10.0 / cfg.bit_period_s, cfg, start_s=dense_dur)
    shifted = decode_strobe_stream(dense_rep[5:], cfg, require_valid_parity=True)
    assert any(f.beacon_id == 42 and f.parity_valid for f in shifted)
    assert all(f.beacon_id == 42 for f in shifted)


def test_strobe_all_ids_mid_frame_no_phantom_ids() -> None:
    cfg = StrobeConfig()
    spb_rate = 1.0 / cfg.bit_period_s
    for bid in (0, 10, 80, 85, 170, 255):
        single = encode_strobe_samples(bid, spb_rate, cfg)
        frame_dur = len(single) * cfg.bit_period_s
        stream = [
            p
            for rep in range(4)
            for p in encode_strobe_samples(bid, spb_rate, cfg, start_s=rep * frame_dur)
        ]
        for offset in range(len(single)):
            frames = decode_strobe_stream(stream[offset:], cfg, require_valid_parity=True)
            assert frames, f"ID {bid} offset {offset} decoded nothing"
            assert all(f.beacon_id == bid for f in frames)


def test_optical_beacon_rejects_non_finite_timestamps():
    tracker = OpticalBeaconTracker(bearing_ttl_s=5.0)
    for bad_ts in (float("nan"), float("inf"), float("-inf")):
        obs = BearingObservation(
            observer_id="obs1",
            observer_pos=Vec3(0.0, 0.0, 0.0),
            azimuth_rad=0.1,
            beacon_id=1,
            timestamp_s=bad_ts,
        )
        with pytest.raises(ValueError, match="timestamp_s"):
            tracker.add_bearing(obs)
        with pytest.raises(ValueError, match="min_timestamp_s"):
            tracker.prune(bad_ts)


def test_strobe_rejects_positive_dark_level_below_contrast_floor() -> None:
    cfg = StrobeConfig(bit_period_s=0.02, id_bits=8, parity_bit=True)
    nominal = encode_strobe_samples(0x5A, 200.0, cfg, low_intensity=0.05, high_intensity=1.0)
    frames = decode_strobe_stream(nominal, cfg)
    assert len(frames) == 1 and frames[0].beacon_id == 90
    buried = encode_strobe_samples(0x5A, 200.0, cfg, low_intensity=1e-12, high_intensity=2e-12)
    with pytest.raises(ValueError, match="positive sample low intensity must be at least 1e-9"):
        decode_strobe_stream(buried, cfg)
    at_floor = encode_strobe_samples(0x5A, 200.0, cfg, low_intensity=1e-9, high_intensity=2e-9)
    floor_frames = decode_strobe_stream(at_floor, cfg)
    assert len(floor_frames) == 1 and floor_frames[0].beacon_id == 90
    zero_dark = encode_strobe_samples(0x5A, 200.0, cfg, low_intensity=0.0, high_intensity=1.0)
    zero_frames = decode_strobe_stream(zero_dark, cfg)
    assert len(zero_frames) == 1 and zero_frames[0].beacon_id == 90


def test_strobe_rejects_zero_dark_level_under_contrast_floor() -> None:
    cfg = StrobeConfig(bit_period_s=0.02, id_bits=8, parity_bit=True)
    nominal = encode_strobe_samples(0x5A, 200.0, cfg, low_intensity=0.05, high_intensity=1.0)
    frames = decode_strobe_stream(nominal, cfg)
    assert len(frames) == 1 and frames[0].beacon_id == 90
    for high in (1e-12, 1e-9):
        buried = encode_strobe_samples(0x5A, 200.0, cfg, low_intensity=0.0, high_intensity=high)
        with pytest.raises(
            ValueError, match="zero dark level needs a bright pulse above the contrast floor"
        ):
            decode_strobe_stream(buried, cfg)
    at_floor = encode_strobe_samples(0x5A, 200.0, cfg, low_intensity=0.0, high_intensity=1.5e-9)
    floor_frames = decode_strobe_stream(at_floor, cfg)
    assert len(floor_frames) == 1 and floor_frames[0].beacon_id == 90
    bright = encode_strobe_samples(0x5A, 200.0, cfg, low_intensity=0.0, high_intensity=1.0)
    bright_frames = decode_strobe_stream(bright, cfg)
    assert len(bright_frames) == 1 and bright_frames[0].beacon_id == 90


def test_decode_strobe_stream_rejects_sample_inside_slot_pad() -> None:
    cfg = StrobeConfig(
        bit_period_s=1.0,
        preamble_bits=(1,),
        id_bits=1,
        parity_bit=False,
        threshold=0.5,
        min_contrast=1.5,
    )
    base = [StrobePulse(0.0, 0.0), StrobePulse(0.0, 1.0)]

    with pytest.raises(ValueError) as err:
        decode_strobe_stream(base + [StrobePulse(1.0 - 1e-9, 1.0)], cfg)
    assert str(err.value) == "sample slot must match the bit period"

    frames = decode_strobe_stream(base + [StrobePulse(1.0, 1.0)], cfg)
    assert len(frames) == 1 and frames[0].beacon_id == 1 and frames[0].bit_count == 2

    assert decode_strobe_stream(base + [StrobePulse(0.5, 1.0)], cfg) == []


def test_triangulate_rejects_cross_sine_below_gdop_floor() -> None:
    cfg = replace(TriangulationConfig(), min_cross_sin=1e-9, max_range_m=1e9)

    def observers(y: float) -> list[BearingObservation]:
        return [
            BearingObservation("a", Vec3(0, 0, 0), math.atan2(y, 0.5)),
            BearingObservation("b", Vec3(1, 0, 0), math.atan2(y, -0.5)),
        ]

    assert triangulate_bearings(observers(10), cfg).gdop_proxy == pytest.approx(10.02500000000001)
    assert triangulate_bearings(observers(100), cfg).gdop_proxy == pytest.approx(100.00250000000091)
    for y in (1e6, 1e7):
        with pytest.raises(ValueError, match="bearing cross sine must be at least 1e-6"):
            triangulate_bearings(observers(y), cfg)


def test_equal_confidence_mean_z_stays_exact() -> None:
    cfg = TriangulationConfig()

    def circle_obs(confidence: float) -> list[BearingObservation]:
        out: list[BearingObservation] = []
        for i in range(10):
            ang = 2.0 * math.pi * i / 10.0
            x = 100.0 * math.cos(ang)
            y = 100.0 * math.sin(ang)
            out.append(
                BearingObservation(
                    f"o{i}",
                    Vec3(x, y, float(i)),
                    math.atan2(-y, -x),
                    confidence=confidence,
                    beacon_id=1,
                )
            )
        return out

    est_lo = triangulate_bearings(circle_obs(0.1), cfg, force_2d=True, beacon_id=1)
    assert est_lo.is_3d is False
    assert est_lo.position.z == 4.5

    est_hi = triangulate_bearings(circle_obs(0.5), cfg, force_2d=True, beacon_id=1)
    assert est_hi.position.z == 4.5

    mixed: list[BearingObservation] = []
    for i, (conf, z) in enumerate(((0.1, 0.0), (0.2, 1.0), (0.3, 2.0))):
        ang = 2.0 * math.pi * i / 3.0
        x = 100.0 * math.cos(ang)
        y = 100.0 * math.sin(ang)
        mixed.append(
            BearingObservation(f"m{i}", Vec3(x, y, z), math.atan2(-y, -x), confidence=conf)
        )
    est_mix = triangulate_bearings(mixed, cfg, force_2d=True)
    assert 1.2 < est_mix.position.z < 1.5


def test_equal_confidence_matches_unit_weight() -> None:
    cfg = TriangulationConfig()
    target = Vec3(30.0, 40.0, 12.0)
    obs_positions = [Vec3(0.0, 0.0, 12.0), Vec3(60.0, 0.0, 12.0), Vec3(10.0, 70.0, 12.0)]

    def observers(confidence: float) -> list[BearingObservation]:
        out: list[BearingObservation] = []
        for idx, pos in enumerate(obs_positions):
            az, _ = _bearing_to(pos, target)
            out.append(
                BearingObservation(f"uav-{idx}", pos, az, confidence=confidence, beacon_id=7)
            )
        return out

    est_unit = triangulate_bearings(observers(1.0), cfg, force_2d=True, beacon_id=7)
    est_lo = triangulate_bearings(observers(0.1), cfg, force_2d=True, beacon_id=7)
    assert est_lo.position.x == est_unit.position.x
    assert est_lo.position.y == est_unit.position.y
    est_mid = triangulate_bearings(observers(0.5), cfg, force_2d=True, beacon_id=7)
    assert est_mid.position.x == est_unit.position.x
    assert est_mid.position.y == est_unit.position.y

    mixed: list[BearingObservation] = []
    confs = (1.0, 1.0, 0.05)
    for idx, (pos, conf) in enumerate(zip(obs_positions, confs)):
        az, _ = _bearing_to(pos, target)
        mixed.append(BearingObservation(f"m{idx}", pos, az, confidence=conf, beacon_id=7))
    est_mix = triangulate_bearings(mixed, cfg, force_2d=True, beacon_id=7)
    assert est_mix.position.x != est_unit.position.x
    assert est_mix.position.y != est_unit.position.y
