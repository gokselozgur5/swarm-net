"""Unit tests for lossless delta-varint and ZigZag telemetry compression."""

from pathlib import Path
import struct
import subprocess
import zlib

import pytest

from swarm_net.telemetry_compress import (
    FRAME_MAGIC,
    FormatMismatch,
    QuantizationConfig,
    QuantizedSample,
    TelemetrySample,
    archive_format_id,
    compress_frame,
    compress_telemetry,
    import_telemetry_archive,
    decode_svarint,
    decode_uvarint,
    decompress_frame,
    decompress_telemetry,
    dequantize_sample,
    open_telemetry_archive,
    save_telemetry_archive,
    MissingProfile,
    encode_svarint,
    encode_uvarint,
    measure_compression,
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


def test_integer_vector_branch_does_not_declare_floats(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.chdir(tmp_path)
    proc = subprocess.run(
        [
            "mypy",
            "--follow-imports=silent",
            "--ignore-missing-imports",
            "--check-untyped-defs",
            "swarm_net/telemetry_compress.py",
        ],
        cwd=Path(__file__).resolve().parents[1],
        capture_output=True,
        text=True,
        check=False,
    )
    report = proc.stdout + proc.stderr
    assert 'Argument 1 to "_require_int" has incompatible type' not in report
    assert proc.returncode == 0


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


def test_frame_lossless_roundtrip_empty_single_and_dynamic() -> None:
    assert decompress_frame(compress_frame([])) == ()
    single = (QuantizedSample(500, (-120, 45, 9000), (12, -3, 0), 9950),)
    assert decompress_frame(compress_frame(single)) == single
    trajectory = tuple(
        QuantizedSample(
            timestamp_ms=1000 + i * 50,
            pos_q=(100000 + i * 45, -25000 - i * 18, 30000 + ((-1) ** i) * 7),
            vel_q=(900 + (i % 5), -360 - (i % 3), ((-1) ** i) * 14),
            battery_q=10000 - i,
        )
        for i in range(40)
    )
    frame = compress_frame(trajectory)
    assert frame.startswith(FRAME_MAGIC)
    assert decompress_frame(frame) == trajectory


def test_frame_rejects_corruption_and_malformed_headers() -> None:
    frame = bytearray(compress_frame([QuantizedSample(100, (1, 2, 3), (4, 5, 6), 8000)]))
    bad_magic = b"NOPE" + bytes(frame[4:])
    with pytest.raises(ValueError, match="magic"):
        decompress_frame(bad_magic)
    flipped = bytearray(frame)
    flipped[7] ^= 0x01
    with pytest.raises(ValueError, match="CRC mismatch"):
        decompress_frame(flipped)
    bad_ver = bytearray(frame)
    bad_ver[4] = 9
    bad_ver[-4:] = struct.pack(">I", zlib.crc32(bad_ver[:-4]) & 0xFFFFFFFF)
    with pytest.raises(ValueError, match="version"):
        decompress_frame(bad_ver)
    with pytest.raises(ValueError, match="too short"):
        decompress_frame(frame[:8])


def test_end_to_end_telemetry_stream_and_compression_stats() -> None:
    cfg = QuantizationConfig()
    stream = tuple(
        TelemetrySample(
            timestamp_ms=10_000 + i * 50,
            position=(500.0 + i * 0.04, -120.0 + i * 0.02, 45.0),
            velocity=(0.8, 0.4, 0.0),
            battery_pct=95.0 - i * 0.01,
        )
        for i in range(100)
    )
    frame = compress_telemetry(stream, cfg)
    recovered = decompress_telemetry(frame, cfg)
    assert len(recovered) == len(stream)
    for orig, rec in zip(stream, recovered):
        assert rec.timestamp_ms == orig.timestamp_ms
        assert abs(rec.battery_pct - orig.battery_pct) <= cfg.battery_step_pct / 2.0 + 1e-12
    q_stream = tuple(quantize_sample(s, cfg) for s in stream)
    stats = measure_compression(q_stream)
    assert stats.sample_count == 100
    assert stats.compressed_bytes == len(frame)
    assert stats.compression_ratio > 4.0
    assert stats.bytes_per_sample < 16.0
    empty_stats = measure_compression([])
    assert (empty_stats.sample_count, empty_stats.raw_bytes, empty_stats.bytes_per_sample) == (0, 0, 0.0)


def test_frame_rejects_trailing_bytes_and_bad_flags() -> None:
    raw = bytearray(compress_frame([QuantizedSample(0, (0, 0, 0), (0, 0, 0), 100)]))
    trailing = bytearray(raw[:-4]) + b"\x00"
    trailing += struct.pack(">I", zlib.crc32(trailing) & 0xFFFFFFFF)
    with pytest.raises(ValueError, match="trailing"):
        decompress_frame(trailing)
    bad_flags = bytearray(raw)
    bad_flags[5] = 1
    bad_flags[-4:] = struct.pack(">I", zlib.crc32(bad_flags[:-4]) & 0xFFFFFFFF)
    with pytest.raises(ValueError, match="flags"):
        decompress_frame(bad_flags)


def test_offline_archive_retains_custom_battery_scale() -> None:
    cfg = QuantizationConfig(battery_step_pct=1.0)
    sample = TelemetrySample(0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 50.0)
    frame, profile_id = save_telemetry_archive((sample,), cfg)
    restored = open_telemetry_archive(frame, profile_id=profile_id)
    limit = cfg.battery_step_pct / 2.0 + 1e-12
    assert abs(restored[0].battery_pct - 50.0) <= limit
    assert decompress_frame(frame)[0].battery_q == quantize_sample(sample, cfg).battery_q
    matched = decompress_telemetry(frame, cfg)
    assert abs(matched[0].battery_pct - 50.0) <= limit
    assert isinstance(open_telemetry_archive(frame), MissingProfile)


def test_archive_ids_differ_before_payload_decode() -> None:
    legacy_python = bytes.fromhex("53575443010000db2ae0f4")
    assert decompress_frame(legacy_python) == ()
    shared = b"SWTC\x01" + b"\xff" * 32
    rust_file = b"SWTR\x01" + b"\xff" * 32
    with pytest.raises(FormatMismatch, match="format mismatch"):
        import_telemetry_archive(shared, producer=None)
    with pytest.raises(FormatMismatch, match="format mismatch"):
        import_telemetry_archive(rust_file, producer="python")
    assert import_telemetry_archive(legacy_python, producer="python") == ()
    assert archive_format_id(b"SWTP\x01") == "SWTP"
    assert archive_format_id(b"SWTR\x01") == "SWTR"
    assert compress_frame([])[:4] == b"SWTP"
