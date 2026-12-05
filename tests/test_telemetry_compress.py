"""Unit tests for lossless delta-varint and ZigZag telemetry compression."""

import pytest

from swarm_net.telemetry_compress import (
    QuantizationConfig,
    QuantizedSample,
    TelemetrySample,
    decode_svarint,
    decode_uvarint,
    dequantize_sample,
    encode_svarint,
    encode_uvarint,
    quantize_sample,
    zigzag_decode,
    zigzag_encode,
)


def test_zigzag_and_varint_roundtrips() -> None:
    values = [0, -1, 1, -2, 2, -127, 127, -128, 128, -65535, 65535, -(2**62), 2**62 - 1]
    assert [zigzag_encode(v) for v in [0, -1, 1, -2, 2]] == [0, 1, 2, 3, 4]
    for value in values:
        encoded = zigzag_encode(value)
        assert zigzag_decode(encoded) == value
        buf = encode_svarint(value)
        decoded, next_offset = decode_svarint(buf, 0)
        assert decoded == value
        assert next_offset == len(buf)


def test_uvarint_errors_and_offsets() -> None:
    packed = encode_uvarint(0) + encode_uvarint(300) + encode_svarint(-42)
    v0, off = decode_uvarint(packed, 0)
    v1, off = decode_uvarint(packed, off)
    v2, off = decode_svarint(packed, off)
    assert (v0, v1, v2, off) == (0, 300, -42, len(packed))
    with pytest.raises(ValueError, match="truncated varint"):
        decode_uvarint(b"\x80")
    with pytest.raises(ValueError, match="maximum byte length"):
        decode_uvarint(b"\x80" * 12)
    with pytest.raises(ValueError, match=">= 0"):
        encode_uvarint(-1)


def test_model_validation_rejects_bad_inputs() -> None:
    with pytest.raises(ValueError, match="pos_step_m"):
        QuantizationConfig(pos_step_m=0.0)
    with pytest.raises(TypeError, match="int"):
        QuantizedSample(timestamp_ms=True, pos_q=(0, 0, 0), vel_q=(0, 0, 0), battery_q=10)
    with pytest.raises(ValueError, match="battery_pct"):
        TelemetrySample(timestamp_ms=10, position=(0.0, 0.0, 0.0), velocity=(0.0, 0.0, 0.0), battery_pct=101.0)
    with pytest.raises(ValueError, match="finite"):
        TelemetrySample(timestamp_ms=10, position=(float("nan"), 0.0, 0.0), velocity=(0.0, 0.0, 0.0), battery_pct=50.0)


def test_quantize_and_dequantize_error_bounds() -> None:
    cfg = QuantizationConfig(pos_step_m=0.01, vel_step_mps=0.05, battery_step_pct=0.25)
    raw = TelemetrySample(
        timestamp_ms=1250,
        position=(123.456, -45.678, 88.901),
        velocity=(-3.42, 7.89, 0.12),
        battery_pct=87.64,
    )
    q = quantize_sample(raw, cfg)
    restored = dequantize_sample(q, cfg)
    assert restored.timestamp_ms == raw.timestamp_ms
    for a, b in zip(restored.position, raw.position):
        assert abs(a - b) <= cfg.pos_step_m / 2.0 + 1e-12
    for a, b in zip(restored.velocity, raw.velocity):
        assert abs(a - b) <= cfg.vel_step_mps / 2.0 + 1e-12
    assert abs(restored.battery_pct - raw.battery_pct) <= cfg.battery_step_pct / 2.0 + 1e-12
    clamped = dequantize_sample(QuantizedSample(0, (0, 0, 0), (0, 0, 0), 500), cfg)
    assert clamped.battery_pct == 100.0
