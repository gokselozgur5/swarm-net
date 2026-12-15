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


def test_validate_modem_config_rejects_tone_spacing_inside_slop() -> None:
    validate_modem_config(ModemConfig(mark_freq_hz=2.0, space_freq_hz=1.0, symbol_duration_s=1.0))
    validate_modem_config(ModemConfig(mark_freq_hz=2.5, space_freq_hz=1.0, symbol_duration_s=1.0))
    with pytest.raises(SymbolDurationGuardError) as reach_err:
        validate_modem_config(
            ModemConfig(
                mark_freq_hz=1.0,
                space_freq_hz=9.999999717180685e-10,
                symbol_duration_s=1.0,
            )
        )
    assert str(reach_err.value) == "tone spacing * symbol_duration_s must reach 1.0"
    with pytest.raises(SymbolDurationGuardError) as below_err:
        validate_modem_config(
            ModemConfig(
                mark_freq_hz=1.0,
                space_freq_hz=1.000000082740371e-09,
                symbol_duration_s=1.0,
            )
        )
    assert str(below_err.value) == "tone spacing * symbol_duration_s must be >= 1.0"
    with pytest.raises(SymbolDurationGuardError) as short_err:
        validate_modem_config(ModemConfig(mark_freq_hz=1.5, space_freq_hz=1.0, symbol_duration_s=1.0))
    assert str(short_err.value) == "tone spacing * symbol_duration_s must be >= 1.0"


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


def test_doppler_and_symbol_duration_guards() -> None:
    cfg = ModemConfig()
    shift_m, shift_s = guard_doppler_and_symbol_duration(cfg, relative_speed_mps=5.0, delay_spread_s=0.005)
    assert math.isclose(shift_m, compute_doppler_shift_hz(cfg.mark_freq_hz, 5.0), rel_tol=1e-9)
    assert shift_m > shift_s > 0.0
    with pytest.raises(DopplerGuardError):
        guard_doppler_and_symbol_duration(cfg, relative_speed_mps=20.0)
    with pytest.raises(DopplerGuardError):
        guard_doppler_and_symbol_duration(ModemConfig(max_doppler_hz=15.0), relative_speed_mps=5.0)
    with pytest.raises(SymbolDurationGuardError):
        guard_doppler_and_symbol_duration(cfg, delay_spread_s=0.015)


def test_fsk_encode_decode_round_trip_with_doppler_and_bit_offset() -> None:
    cfg = ModemConfig()
    pkt = encode_packet(b"beacon-telemetry-ok", seq=99, cfg=cfg, relative_speed_mps=-4.0, delay_spread_s=0.004)
    assert len(pkt.frequencies_hz) == len(pkt.bits) == len(pkt.frame.wire_bytes) * 8
    assert math.isclose(pkt.duration_s, len(pkt.bits) * cfg.symbol_duration_s, rel_tol=1e-9)

    rx_tones = (1210.0, 1790.0, 1205.0) + apply_doppler_to_tones(pkt.frequencies_hz, -4.0, cfg.speed_of_sound_mps)
    decoded = decode_packet(rx_tones, cfg=cfg, relative_speed_mps=-4.0, delay_spread_s=0.004)
    assert decoded == pkt.frame

    with pytest.raises(SyncWordNotFoundError):
        decode_packet([1200.0] * 40, cfg=cfg)


def test_parse_frame_rejects_rust_frame_with_sync_word_not_found() -> None:
    # Rust encode_packet(src=1, dst=2, seq=7, payload=b"HELLO") with Rust sync word 0x2DD5.
    rust_frame = bytes.fromhex("aaaaaaaa2dd50102070548454c4c4f7e68")
    with pytest.raises(SyncWordNotFoundError):
        parse_frame(rust_frame)
