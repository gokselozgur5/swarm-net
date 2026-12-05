"""Tests for IR/visible optical strobe decoding and bearing triangulation."""

import math
import pytest

from swarm_net.models import Vec3
from swarm_net.optical_beacon import (
    BearingObservation,
    OpticalBeaconTracker,
    StrobeConfig,
    StrobePulse,
    TriangulationConfig,
    bearing_to_unit_vector,
    decode_strobe_stream,
    encode_strobe_samples,
    triangulate_bearings,
)


def test_config_validation() -> None:
    with pytest.raises(ValueError):
        decode_strobe_stream([StrobePulse(0.0, 1.0)], StrobeConfig(bit_period_s=0.0))
    with pytest.raises(ValueError):
        decode_strobe_stream([StrobePulse(0.0, 1.0)], StrobeConfig(id_bits=0))
    with pytest.raises(ValueError):
        triangulate_bearings([], TriangulationConfig(min_cross_sin=1.0))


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
    noisy = observations + [BearingObservation("noisy", Vec3(50.0, 60.0, 12.0), observations[0].azimuth_rad + 0.3, confidence=0.05, beacon_id=7)]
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
