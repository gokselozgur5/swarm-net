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
