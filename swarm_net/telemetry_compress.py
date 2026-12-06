"""Lossless delta-varint and ZigZag telemetry frame compressor and decompressor.

SWTP version 1 pairs the Python producer with the Python reader.
SWTR version 1 pairs the Rust producer with the Rust reader.
Legacy SWTC version 1 needs an explicit producer before either reader runs.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import struct
from typing import Sequence
import zlib

FRAME_MAGIC = b"SWTP"
LEGACY_FRAME_MAGIC = b"SWTC"
RUST_FRAME_MAGIC = b"SWTR"
FRAME_VERSION = 1
FRAME_FLAGS_NONE = 0
HEADER_SIZE = 6
CRC_SIZE = 4
RAW_BYTES_PER_SAMPLE = 64
MAX_VARINT_BYTES = 11
_CHANNEL_COUNT = 8


class FormatMismatch(ValueError):
    """Archive magic does not name one producer and reader pair."""


def _require_positive_finite(value: float, name: str) -> float:
    """Validate that a floating-point parameter is finite and strictly positive."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"{name} must be a real number")
    val = float(value)
    if not math.isfinite(val) or val <= 0.0:
        raise ValueError(f"{name} must be finite and > 0")
    return val


@dataclass(frozen=True)
class QuantizationConfig:
    """Quantization step sizes for position, velocity, and battery channels."""

    pos_step_m: float = 0.001
    vel_step_mps: float = 0.001
    battery_step_pct: float = 0.01

    def __post_init__(self) -> None:
        _require_positive_finite(self.pos_step_m, "pos_step_m")
        _require_positive_finite(self.vel_step_mps, "vel_step_mps")
        _require_positive_finite(self.battery_step_pct, "battery_step_pct")


def _require_int(value: int, name: str) -> int:
    """Validate that a field is an integer and not a boolean."""
    if isinstance(value, bool) or not isinstance(value, int):
        raise TypeError(f"{name} must be an int")
    return value


def _require_int_vec3(vec: tuple[int, int, int], name: str) -> None:
    """Validate a 3-element integer tuple."""
    if not isinstance(vec, tuple) or len(vec) != 3:
        raise ValueError(f"{name} must be a 3-tuple")
    for idx, item in enumerate(vec):
        _require_int(item, f"{name}[{idx}]")


def _require_finite_vec3(vec: tuple[float, float, float], name: str) -> None:
    """Validate a 3-element finite coordinate or velocity tuple."""
    if not isinstance(vec, tuple) or len(vec) != 3:
        raise ValueError(f"{name} must be a 3-tuple")
    for idx, item in enumerate(vec):
        if isinstance(item, bool) or not isinstance(item, (int, float)) or not math.isfinite(float(item)):
            raise ValueError(f"{name}[{idx}] must be finite")


@dataclass(frozen=True)
class TelemetrySample:
    """Raw floating-point telemetry sample for position, velocity, and battery."""

    timestamp_ms: int
    position: tuple[float, float, float]
    velocity: tuple[float, float, float]
    battery_pct: float

    def __post_init__(self) -> None:
        if _require_int(self.timestamp_ms, "timestamp_ms") < 0:
            raise ValueError("timestamp_ms must be >= 0")
        _require_finite_vec3(self.position, "position")
        _require_finite_vec3(self.velocity, "velocity")
        if isinstance(self.battery_pct, bool) or not math.isfinite(float(self.battery_pct)):
            raise ValueError("battery_pct must be finite")
        if not 0.0 <= float(self.battery_pct) <= 100.0:
            raise ValueError("battery_pct must be in [0.0, 100.0]")


@dataclass(frozen=True)
class QuantizedSample:
    """Integer quantized telemetry sample used for lossless delta-varint coding."""

    timestamp_ms: int
    pos_q: tuple[int, int, int]
    vel_q: tuple[int, int, int]
    battery_q: int

    def __post_init__(self) -> None:
        if _require_int(self.timestamp_ms, "timestamp_ms") < 0:
            raise ValueError("timestamp_ms must be >= 0")
        _require_int_vec3(self.pos_q, "pos_q")
        _require_int_vec3(self.vel_q, "vel_q")
        _require_int(self.battery_q, "battery_q")


@dataclass(frozen=True)
class CompressionStats:
    """Summary metrics for a compressed telemetry frame."""

    sample_count: int
    raw_bytes: int
    compressed_bytes: int
    compression_ratio: float
    bytes_per_sample: float


def zigzag_encode(value: int) -> int:
    """Map a signed integer onto unsigned integers with small-magnitude preservation."""
    val = _require_int(value, "value")
    return val << 1 if val >= 0 else ((-val) << 1) - 1


def zigzag_decode(encoded: int) -> int:
    """Recover a signed integer from its ZigZag-encoded unsigned value."""
    val = _require_int(encoded, "encoded")
    if val < 0:
        raise ValueError("encoded value must be >= 0")
    return (val >> 1) ^ -(val & 1)


def encode_uvarint(value: int) -> bytes:
    """Encode a non-negative integer as unsigned LEB128 bytes."""
    val = _require_int(value, "value")
    if val < 0:
        raise ValueError("uvarint value must be >= 0")
    out = bytearray()
    while True:
        byte = val & 0x7F
        val >>= 7
        if val:
            out.append(byte | 0x80)
        else:
            out.append(byte)
            break
        if len(out) >= MAX_VARINT_BYTES:
            raise ValueError("uvarint exceeds maximum byte length")
    return bytes(out)


def decode_uvarint(data: bytes | bytearray | memoryview, offset: int = 0) -> tuple[int, int]:
    """Decode an unsigned LEB128 varint from data starting at offset."""
    view = memoryview(data)
    if offset < 0:
        raise ValueError("offset must be >= 0")
    result = 0
    shift = 0
    pos = offset
    for _ in range(MAX_VARINT_BYTES):
        if pos >= len(view):
            raise ValueError("truncated varint")
        byte = view[pos]
        pos += 1
        result |= (byte & 0x7F) << shift
        if not (byte & 0x80):
            return result, pos
        shift += 7
    raise ValueError("varint exceeds maximum byte length")


def encode_svarint(value: int) -> bytes:
    """Encode a signed integer using ZigZag mapping followed by LEB128 varint."""
    return encode_uvarint(zigzag_encode(value))


def decode_svarint(data: bytes | bytearray | memoryview, offset: int = 0) -> tuple[int, int]:
    """Decode a ZigZag-mapped signed LEB128 varint starting at offset."""
    raw, next_offset = decode_uvarint(data, offset)
    return zigzag_decode(raw), next_offset


def quantize_value(value: float, step: float) -> int:
    """Quantize a finite floating-point scalar to the nearest integer step."""
    step_val = _require_positive_finite(step, "step")
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value)):
        raise ValueError("value must be finite")
    return round(float(value) / step_val)


def quantize_sample(
    sample: TelemetrySample,
    config: QuantizationConfig = QuantizationConfig(),
) -> QuantizedSample:
    """Quantize a floating-point telemetry sample into integer grid coordinates."""
    px, py, pz = sample.position
    vx, vy, vz = sample.velocity
    return QuantizedSample(
        timestamp_ms=sample.timestamp_ms,
        pos_q=(quantize_value(px, config.pos_step_m), quantize_value(py, config.pos_step_m), quantize_value(pz, config.pos_step_m)),
        vel_q=(quantize_value(vx, config.vel_step_mps), quantize_value(vy, config.vel_step_mps), quantize_value(vz, config.vel_step_mps)),
        battery_q=quantize_value(sample.battery_pct, config.battery_step_pct),
    )


def dequantize_sample(
    qsample: QuantizedSample,
    config: QuantizationConfig = QuantizationConfig(),
) -> TelemetrySample:
    """Reconstruct a floating-point telemetry sample from quantized integer fields."""
    qx, qy, qz = qsample.pos_q
    ux, uy, uz = qsample.vel_q
    ps, vs = config.pos_step_m, config.vel_step_mps
    bat = max(0.0, min(100.0, qsample.battery_q * config.battery_step_pct))
    return TelemetrySample(
        timestamp_ms=qsample.timestamp_ms,
        position=(0.0 if qx == 0 else qx * ps, 0.0 if qy == 0 else qy * ps, 0.0 if qz == 0 else qz * ps),
        velocity=(0.0 if ux == 0 else ux * vs, 0.0 if uy == 0 else uy * vs, 0.0 if uz == 0 else uz * vs),
        battery_pct=0.0 if bat == 0.0 else bat,
    )


def _sample_channels(sample: QuantizedSample) -> tuple[int, ...]:
    """Flatten a QuantizedSample into an ordered 8-channel integer tuple."""
    return (
        sample.timestamp_ms,
        *sample.pos_q,
        *sample.vel_q,
        sample.battery_q,
    )


def compress_frame(samples: Sequence[QuantizedSample]) -> bytes:
    """Compress quantized telemetry samples into a delta-varint ZigZag frame with CRC-32."""
    buf = bytearray(FRAME_MAGIC)
    buf.append(FRAME_VERSION)
    buf.append(FRAME_FLAGS_NONE)
    buf.extend(encode_uvarint(len(samples)))
    prev = (0,) * _CHANNEL_COUNT
    for sample in samples:
        if not isinstance(sample, QuantizedSample):
            raise TypeError("samples must contain QuantizedSample instances")
        curr = _sample_channels(sample)
        for cur_val, prev_val in zip(curr, prev):
            buf.extend(encode_svarint(cur_val - prev_val))
        prev = curr
    crc = zlib.crc32(buf) & 0xFFFFFFFF
    buf.extend(struct.pack(">I", crc))
    return bytes(buf)


def _validate_frame(view: memoryview) -> memoryview:
    """Validate frame header magic, version, flags, and CRC-32 trailer."""
    if len(view) < HEADER_SIZE + 1 + CRC_SIZE:
        raise ValueError("frame too short")
    magic = bytes(view[:4])
    if magic == RUST_FRAME_MAGIC:
        raise FormatMismatch("format mismatch")
    if magic != FRAME_MAGIC and magic != LEGACY_FRAME_MAGIC:
        raise ValueError("invalid frame magic")
    if view[4] != FRAME_VERSION:
        raise ValueError(f"unsupported frame version: {view[4]}")
    if view[5] != FRAME_FLAGS_NONE:
        raise ValueError(f"unsupported frame flags: {view[5]}")
    payload = view[:-CRC_SIZE]
    expected_crc = struct.unpack(">I", view[-CRC_SIZE:])[0]
    if (zlib.crc32(payload) & 0xFFFFFFFF) != expected_crc:
        raise ValueError("frame CRC mismatch")
    return payload


def archive_format_id(data: bytes | bytearray | memoryview) -> str:
    """Read the format id from the envelope without decoding the payload."""
    view = memoryview(data)
    if len(view) < 5:
        raise ValueError("frame too short")
    magic = bytes(view[:4])
    if view[4] == FRAME_VERSION and magic in (FRAME_MAGIC, RUST_FRAME_MAGIC):
        return magic.decode("ascii")
    raise FormatMismatch("format mismatch")


def import_telemetry_archive(
    data: bytes | bytearray | memoryview,
    producer: str | None = None,
) -> tuple[QuantizedSample, ...]:
    """Import an archive. Legacy SWTC requires producer 'python'."""
    view = memoryview(data)
    if len(view) < 5:
        raise ValueError("frame too short")
    magic = bytes(view[:4])
    if magic == LEGACY_FRAME_MAGIC and producer != "python":
        raise FormatMismatch("format mismatch")
    if magic == RUST_FRAME_MAGIC or (magic == FRAME_MAGIC and producer not in (None, "python")):
        raise FormatMismatch("format mismatch")
    return decompress_frame(data)


def decompress_frame(data: bytes | bytearray | memoryview) -> tuple[QuantizedSample, ...]:
    """Decompress a delta-varint ZigZag frame into quantized telemetry samples."""
    payload = _validate_frame(memoryview(data))
    count, offset = decode_uvarint(payload, HEADER_SIZE)
    if offset + count * _CHANNEL_COUNT > len(payload):
        raise ValueError("truncated frame payload")
    prev = [0] * _CHANNEL_COUNT
    samples: list[QuantizedSample] = []
    for _ in range(count):
        for idx in range(_CHANNEL_COUNT):
            delta, offset = decode_svarint(payload, offset)
            prev[idx] += delta
        samples.append(QuantizedSample(prev[0], (prev[1], prev[2], prev[3]), (prev[4], prev[5], prev[6]), prev[7]))
    if offset != len(payload):
        raise ValueError("trailing bytes in frame payload")
    return tuple(samples)


def compress_telemetry(
    samples: Sequence[TelemetrySample],
    config: QuantizationConfig = QuantizationConfig(),
) -> bytes:
    """Quantize with config. Frames store integers; save the profile id with them."""
    quantized = [quantize_sample(sample, config) for sample in samples]
    return compress_frame(quantized)


def decompress_telemetry(
    data: bytes | bytearray | memoryview,
    config: QuantizationConfig = QuantizationConfig(),
) -> tuple[TelemetrySample, ...]:
    """Scale integers with config. Missing provenance is MissingProfile on open."""
    return tuple(dequantize_sample(q, config) for q in decompress_frame(data))


@dataclass(frozen=True)
class MissingProfile:
    """No stored scale and no explicit config was supplied."""


def quantization_profile_id(config: QuantizationConfig) -> str:
    """Id encoding position, velocity, and battery steps."""
    return f"{config.pos_step_m:.12g},{config.vel_step_mps:.12g},{config.battery_step_pct:.12g}"


def _config_from_profile_id(profile_id: str) -> QuantizationConfig:
    parts = profile_id.split(",")
    if len(parts) != 3:
        raise ValueError("invalid quantization profile id")
    return QuantizationConfig(*(float(part) for part in parts))


def save_telemetry_archive(
    samples: Sequence[TelemetrySample],
    config: QuantizationConfig = QuantizationConfig(),
) -> tuple[bytes, str]:
    """Return the compressed frame and the profile id to keep beside it."""
    return compress_telemetry(samples, config), quantization_profile_id(config)


def open_telemetry_archive(
    data: bytes | bytearray | memoryview,
    profile_id: str | None = None,
    config: QuantizationConfig | None = None,
) -> tuple[TelemetrySample, ...] | MissingProfile:
    """Use a saved profile id or an explicit config; else MissingProfile."""
    if profile_id is not None:
        return decompress_telemetry(data, _config_from_profile_id(profile_id))
    if config is not None:
        return decompress_telemetry(data, config)
    return MissingProfile()


def measure_compression(samples: Sequence[QuantizedSample]) -> CompressionStats:
    """Compress samples and compute raw versus compressed size statistics."""
    compressed = compress_frame(samples)
    count = len(samples)
    raw_bytes = count * RAW_BYTES_PER_SAMPLE
    comp_bytes = len(compressed)
    ratio = raw_bytes / comp_bytes if comp_bytes > 0 else 0.0
    bps = comp_bytes / count if count > 0 else 0.0
    return CompressionStats(
        sample_count=count,
        raw_bytes=raw_bytes,
        compressed_bytes=comp_bytes,
        compression_ratio=ratio,
        bytes_per_sample=bps,
    )

