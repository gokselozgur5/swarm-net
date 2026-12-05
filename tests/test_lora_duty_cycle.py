"""Unit tests for LoRa sub-GHz duty-cycle and Semtech Time-on-Air regulator."""

import math
import pytest

from swarm_net.lora_duty_cycle import (
    DutyCycleConfig,
    DutyDenialReason,
    LoRaDutyCycleRegulator,
    LoRaModemParams,
    compute_airtime,
    validate_duty_config,
    validate_modem_params,
)


def test_validation_rejects_invalid_modem_and_duty_configs() -> None:
    validate_modem_params(LoRaModemParams())
    validate_duty_config(DutyCycleConfig())
    bad_modems = (
        LoRaModemParams(sf=6), LoRaModemParams(sf=13), LoRaModemParams(bandwidth_hz=0.0),
        LoRaModemParams(coding_rate=5), LoRaModemParams(preamble_symbols=5), LoRaModemParams(payload_bytes=-1),
    )
    for bad in bad_modems:
        with pytest.raises(ValueError):
            validate_modem_params(bad)
    bad_cfgs = (
        DutyCycleConfig(duty_cycle_limit=0.0), DutyCycleConfig(duty_cycle_limit=1.1),
        DutyCycleConfig(window_s=0.0), DutyCycleConfig(min_gap_s=-0.1),
        DutyCycleConfig(max_payload_bytes=0), DutyCycleConfig(max_tx_airtime_s=0.0),
    )
    for bad in bad_cfgs:
        with pytest.raises(ValueError):
            validate_duty_config(bad)


def test_semtech_airtime_sf7_through_sf12_and_ldro() -> None:
    sf7 = compute_airtime(LoRaModemParams(sf=7, bandwidth_hz=125_000.0, coding_rate=1, payload_bytes=10))
    assert not sf7.low_data_rate_optimized
    assert sf7.payload_symbols == 28
    assert math.isclose(sf7.total_airtime_s, 0.041216, rel_tol=1e-9)
    sf12 = compute_airtime(LoRaModemParams(sf=12, bandwidth_hz=125_000.0, coding_rate=1, payload_bytes=51))
    assert sf12.low_data_rate_optimized
    assert sf12.payload_symbols == 63
    assert math.isclose(sf12.total_airtime_s, 2.465792, rel_tol=1e-9)
    sf11_bw250 = compute_airtime(LoRaModemParams(sf=11, bandwidth_hz=250_000.0, explicit_header=False, crc_enabled=False))
    assert not sf11_bw250.low_data_rate_optimized
    assert sf11_bw250.total_airtime_s < sf12.total_airtime_s
