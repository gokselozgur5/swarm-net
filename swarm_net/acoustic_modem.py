"""Acoustic FSK packet framer and codec with Doppler and timing guards."""

from __future__ import annotations

from dataclasses import dataclass
import math
import struct
from typing import Optional, Sequence

DEFAULT_SPEED_OF_SOUND_MPS = 343.0
DEFAULT_PREAMBLE = b"\xaa\xaa"
DEFAULT_SYNC_WORD = 0x2DD4
MAX_PAYLOAD_BYTES = 255


class AcousticModemError(ValueError):
    """Base error for acoustic FSK framing, guard, and decoding failures."""


class SyncWordNotFoundError(AcousticModemError):
    """Raised when the expected sync word cannot be located in a stream."""


class CrcMismatchError(AcousticModemError):
    """Raised when frame CRC-16 verification fails."""


class DopplerGuardError(AcousticModemError):
    """Raised when Doppler shift violates tone separation or speed limits."""


class SymbolDurationGuardError(AcousticModemError):
    """Raised when symbol duration violates multipath or orthogonality bounds."""


@dataclass(frozen=True)
class ModemConfig:
    """Configuration for acoustic FSK framing, modulation, and channel guards."""

    mark_freq_hz: float = 1800.0
    space_freq_hz: float = 1200.0
    symbol_duration_s: float = 0.01
    speed_of_sound_mps: float = DEFAULT_SPEED_OF_SOUND_MPS
    preamble_bytes: bytes = DEFAULT_PREAMBLE
    sync_word: int = DEFAULT_SYNC_WORD
    max_doppler_hz: float = 50.0
    min_symbol_duration_s: float = 0.002
    max_relative_speed_mps: float = 15.0


@dataclass(frozen=True)
class AcousticFrame:
    """Decoded or framed acoustic packet with sequence, payload, and CRC-16."""

    seq: int
    payload: bytes
    crc16: int
    wire_bytes: bytes


@dataclass(frozen=True)
class EncodedPacket:
    """FSK-modulated bit and tone sequence produced from an acoustic frame."""

    frame: AcousticFrame
    bits: tuple[int, ...]
    frequencies_hz: tuple[float, ...]
    duration_s: float


def validate_modem_config(cfg: ModemConfig) -> None:
    """Validate FSK frequencies, framing headers, and baseline timing guards."""
    floats = (
        cfg.mark_freq_hz, cfg.space_freq_hz, cfg.symbol_duration_s,
        cfg.speed_of_sound_mps, cfg.max_doppler_hz, cfg.min_symbol_duration_s,
        cfg.max_relative_speed_mps,
    )
    if not all(math.isfinite(v) for v in floats):
        raise AcousticModemError("modem config floating-point values must be finite")
    if cfg.mark_freq_hz <= 0.0 or cfg.space_freq_hz <= 0.0 or cfg.speed_of_sound_mps <= 0.0:
        raise AcousticModemError("frequencies and speed_of_sound_mps must be positive")
    if cfg.mark_freq_hz == cfg.space_freq_hz:
        raise AcousticModemError("mark_freq_hz and space_freq_hz must differ")
    if cfg.symbol_duration_s <= 0.0 or cfg.min_symbol_duration_s <= 0.0:
        raise SymbolDurationGuardError("symbol durations must be positive")
    if cfg.max_doppler_hz < 0.0 or cfg.max_relative_speed_mps < 0.0:
        raise DopplerGuardError("Doppler and relative speed limits must be non-negative")
    if not cfg.preamble_bytes or not (0 <= cfg.sync_word <= 0xFFFF):
        raise AcousticModemError("preamble_bytes must be non-empty and sync_word must fit uint16")
    if cfg.symbol_duration_s < cfg.min_symbol_duration_s:
        raise SymbolDurationGuardError("symbol_duration_s is below min_symbol_duration_s")
    tone_sep = abs(cfg.mark_freq_hz - cfg.space_freq_hz) * cfg.symbol_duration_s
    if 1.0 - 1e-9 <= tone_sep < 1.0:
        raise SymbolDurationGuardError("tone spacing * symbol_duration_s must reach 1.0")
    if abs(cfg.mark_freq_hz - cfg.space_freq_hz) * cfg.symbol_duration_s < 1.0 - 1e-9:
        raise SymbolDurationGuardError("tone spacing * symbol_duration_s must be >= 1.0")


def compute_doppler_shift_hz(
    carrier_hz: float,
    relative_speed_mps: float,
    speed_of_sound_mps: float = DEFAULT_SPEED_OF_SOUND_MPS,
) -> float:
    """Compute acoustic Doppler shift (Hz); positive speed indicates closing nodes."""
    if not (math.isfinite(carrier_hz) and math.isfinite(relative_speed_mps) and math.isfinite(speed_of_sound_mps)):
        raise DopplerGuardError("Doppler inputs must be finite")
    if carrier_hz <= 0.0 or speed_of_sound_mps <= 0.0:
        raise DopplerGuardError("carrier_hz and speed_of_sound_mps must be positive")
    if abs(relative_speed_mps) >= speed_of_sound_mps:
        raise DopplerGuardError("relative speed must remain subsonic for acoustic link")
    return carrier_hz * (relative_speed_mps / speed_of_sound_mps)


def guard_doppler_and_symbol_duration(
    cfg: ModemConfig,
    relative_speed_mps: float = 0.0,
    delay_spread_s: float = 0.0,
) -> tuple[float, float]:
    """Verify Doppler shift and symbol duration guards against channel limits."""
    validate_modem_config(cfg)
    if not math.isfinite(delay_spread_s) or delay_spread_s < 0.0:
        raise SymbolDurationGuardError("delay_spread_s must be finite and non-negative")
    if delay_spread_s > cfg.symbol_duration_s:
        raise SymbolDurationGuardError("symbol_duration_s is shorter than multipath delay spread")
    if not math.isfinite(relative_speed_mps) or abs(relative_speed_mps) > cfg.max_relative_speed_mps:
        raise DopplerGuardError("relative_speed_mps exceeds configured max_relative_speed_mps")
    shift_mark = compute_doppler_shift_hz(cfg.mark_freq_hz, relative_speed_mps, cfg.speed_of_sound_mps)
    shift_space = compute_doppler_shift_hz(cfg.space_freq_hz, relative_speed_mps, cfg.speed_of_sound_mps)
    peak_shift = max(abs(shift_mark), abs(shift_space))
    if peak_shift > cfg.max_doppler_hz or 2.0 * peak_shift >= abs(cfg.mark_freq_hz - cfg.space_freq_hz):
        raise DopplerGuardError("Doppler shift exceeds max_doppler_hz or tone separation margin")
    return shift_mark, shift_space


def crc16_ccitt(data: bytes, init: int = 0xFFFF) -> int:
    """Compute CRC-16/CCITT-FALSE (polynomial 0x1021) over payload bytes."""
    crc = init & 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc


def bytes_to_bits(data: bytes) -> tuple[int, ...]:
    """Unpack bytes into an MSB-first tuple of 0/1 bits."""
    return tuple((byte >> shift) & 1 for byte in data for shift in range(7, -1, -1))


def bits_to_bytes(bits: Sequence[int]) -> bytes:
    """Pack an MSB-first sequence of 0/1 bits into bytes."""
    if len(bits) % 8 != 0:
        raise AcousticModemError("bit sequence length must be a multiple of 8")
    out = bytearray()
    for idx in range(0, len(bits), 8):
        val = 0
        for bit in bits[idx : idx + 8]:
            if bit not in (0, 1):
                raise AcousticModemError(f"invalid bit value: {bit!r}")
            val = (val << 1) | bit
        out.append(val)
    return bytes(out)


def build_frame(payload: bytes, seq: int = 0, cfg: Optional[ModemConfig] = None) -> AcousticFrame:
    """Frame payload bytes with preamble, sync word, header, and CRC-16."""
    active = cfg or ModemConfig()
    validate_modem_config(active)
    data = bytes(payload)
    if not (0 <= seq <= 255):
        raise AcousticModemError("seq must be in range 0..255")
    if len(data) > MAX_PAYLOAD_BYTES:
        raise AcousticModemError(f"payload length {len(data)} exceeds {MAX_PAYLOAD_BYTES} bytes")
    body = struct.pack(">BB", seq, len(data)) + data
    crc = crc16_ccitt(body)
    wire = active.preamble_bytes + struct.pack(">H", active.sync_word) + body + struct.pack(">H", crc)
    return AcousticFrame(seq=seq, payload=data, crc16=crc, wire_bytes=wire)


def parse_frame(stream: bytes, cfg: Optional[ModemConfig] = None) -> AcousticFrame:
    """Locate sync word in byte stream, parse frame fields, and verify CRC-16."""
    active = cfg or ModemConfig()
    validate_modem_config(active)
    raw = bytes(stream)
    sync_idx = raw.find(struct.pack(">H", active.sync_word))
    if sync_idx < 0:
        raise SyncWordNotFoundError("sync word not found in byte stream")
    hdr_idx = sync_idx + 2
    if len(raw) < hdr_idx + 4:
        raise AcousticModemError("truncated frame header or CRC")
    seq, length = struct.unpack_from(">BB", raw, hdr_idx)
    payload_end = hdr_idx + 2 + length
    if len(raw) < payload_end + 2:
        raise AcousticModemError("truncated frame payload or CRC")
    payload = raw[hdr_idx + 2 : payload_end]
    (rx_crc,) = struct.unpack_from(">H", raw, payload_end)
    if rx_crc != crc16_ccitt(raw[hdr_idx:payload_end]):
        raise CrcMismatchError("frame CRC-16 verification failed")
    return AcousticFrame(
        seq=seq,
        payload=payload,
        crc16=rx_crc,
        wire_bytes=active.preamble_bytes + raw[sync_idx : payload_end + 2],
    )


def apply_doppler_to_tones(
    frequencies_hz: Sequence[float],
    relative_speed_mps: float,
    speed_of_sound_mps: float = DEFAULT_SPEED_OF_SOUND_MPS,
) -> tuple[float, ...]:
    """Apply acoustic Doppler frequency shift to a sequence of FSK tones."""
    return tuple(f + compute_doppler_shift_hz(f, relative_speed_mps, speed_of_sound_mps) for f in frequencies_hz)


def encode_packet(
    payload: bytes,
    seq: int = 0,
    cfg: Optional[ModemConfig] = None,
    relative_speed_mps: float = 0.0,
    delay_spread_s: float = 0.0,
) -> EncodedPacket:
    """Validate guards, frame payload, and modulate wire bytes into FSK tones."""
    active = cfg or ModemConfig()
    guard_doppler_and_symbol_duration(active, relative_speed_mps=relative_speed_mps, delay_spread_s=delay_spread_s)
    frame = build_frame(payload, seq=seq, cfg=active)
    bits = bytes_to_bits(frame.wire_bytes)
    tones = tuple(active.mark_freq_hz if bit else active.space_freq_hz for bit in bits)
    return EncodedPacket(frame=frame, bits=bits, frequencies_hz=tones, duration_s=len(bits) * active.symbol_duration_s)


def decode_packet(
    tones_hz: Sequence[float],
    cfg: Optional[ModemConfig] = None,
    relative_speed_mps: float = 0.0,
    delay_spread_s: float = 0.0,
) -> AcousticFrame:
    """Demodulate FSK tones with Doppler compensation and bit-aligned sync search."""
    active = cfg or ModemConfig()
    shift_m, shift_s = guard_doppler_and_symbol_duration(active, relative_speed_mps, delay_spread_s)
    if not all(math.isfinite(f) for f in tones_hz):
        raise AcousticModemError("received FSK tone frequencies must be finite")
    mark_rx, space_rx = active.mark_freq_hz + shift_m, active.space_freq_hz + shift_s
    bits = [1 if abs(f - mark_rx) <= abs(f - space_rx) else 0 for f in tones_hz]
    sync_bits = bytes_to_bits(struct.pack(">H", active.sync_word))
    sync_pos = next((i for i in range(len(bits) - 15) if tuple(bits[i : i + 16]) == sync_bits), -1)
    if sync_pos < 0:
        raise SyncWordNotFoundError("sync word bits not found in tone stream")
    aligned = bits[sync_pos : sync_pos + ((len(bits) - sync_pos) // 8) * 8]
    return parse_frame(bits_to_bytes(aligned), cfg=active)
