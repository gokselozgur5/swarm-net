"""Unit tests for acoustic FSK packet framer and codec."""

import math
import pytest

from swarm_net.acoustic_modem import (
    AcousticModemError,
    CrcMismatchError,
    DopplerGuardError,
    ModemConfig,
    SymbolDurationGuardError,
    SyncWordNotFoundError,
    apply_doppler_to_tones,
    bits_to_bytes,
    build_frame,
    bytes_to_bits,
    compute_doppler_shift_hz,
    crc16_ccitt,
    decode_packet,
    encode_packet,
    guard_doppler_and_symbol_duration,
    parse_frame,
    validate_modem_config,
)


def test_config_validation_and_crc16_vector() -> None:
    validate_modem_config(ModemConfig())
    assert crc16_ccitt(b"123456789") == 0x29B1
    raw = b"\x00\xff\x2d\xd4"
    assert bits_to_bytes(bytes_to_bits(raw)) == raw
    for bad in (
        ModemConfig(mark_freq_hz=1200.0, space_freq_hz=1200.0),
        ModemConfig(mark_freq_hz=math.nan),
        ModemConfig(preamble_bytes=b""),
        ModemConfig(sync_word=0x10000),
    ):
        with pytest.raises(AcousticModemError):
            validate_modem_config(bad)
    for bad_timing in (
        ModemConfig(symbol_duration_s=0.001),
        ModemConfig(mark_freq_hz=1250.0, space_freq_hz=1200.0, symbol_duration_s=0.01),
    ):
        with pytest.raises(SymbolDurationGuardError):
            validate_modem_config(bad_timing)


def test_frame_build_parse_and_error_paths() -> None:
    payload = b"swarm-ping-42"
    frame = build_frame(payload, seq=7)
    assert frame.wire_bytes.startswith(b"\xaa\xaa\x2d\xd4")
    assert parse_frame(b"\x00\x11\xff" + frame.wire_bytes + b"\xde\xad") == frame
    assert parse_frame(build_frame(b"", seq=0).wire_bytes).payload == b""

    corrupted = bytearray(frame.wire_bytes)
    corrupted[-1] ^= 0x01
    with pytest.raises(CrcMismatchError):
        parse_frame(bytes(corrupted))
    with pytest.raises(SyncWordNotFoundError):
        parse_frame(b"\xaa\xaa\x00\x00hello")
    with pytest.raises(AcousticModemError):
        parse_frame(frame.wire_bytes[:-3])
    with pytest.raises(AcousticModemError):
        build_frame(b"x" * 256, seq=1)
