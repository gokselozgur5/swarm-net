"""Unit tests for LoRa sub-GHz duty-cycle and Semtech Time-on-Air regulator."""

import math
import pytest

from swarm_net.lora_duty_cycle import (
    DutyCycleConfig,
    DutyDenialReason,
    LoRaDutyCycleRegulator,
    LoRaModemParams,
    TxRecord,
    compute_airtime,
    compute_time_on_air_s,
    estimate_next_available_s,
    latest_tx_end_s,
    prune_expired_records,
    record_window_overlap_s,
    validate_duty_config,
    validate_modem_params,
    window_used_airtime_s,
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


def test_record_window_overlap_s_rejects_non_finite_timestamp() -> None:
    assert record_window_overlap_s(TxRecord(0.0, 10.0, 16, 7), 0.0, 100.0) == 10.0
    with pytest.raises(ValueError):
        record_window_overlap_s(TxRecord(float("nan"), 10.0, 16, 7), 0.0, 100.0)


def test_record_window_overlap_s_rejects_non_finite_win_start_s() -> None:
    record = TxRecord(0.0, 10.0, 16, 7)
    assert record_window_overlap_s(record, 0.0, 100.0) == 10.0
    assert record_window_overlap_s(record, 5.0, 100.0) == 5.0
    with pytest.raises(ValueError):
        record_window_overlap_s(record, float("nan"), 100.0)


def test_record_window_overlap_s_rejects_non_finite_win_end_s() -> None:
    record = TxRecord(0.0, 10.0, 16, 7)
    assert record_window_overlap_s(record, 0.0, 100.0) == 10.0
    assert record_window_overlap_s(record, 0.0, 4.0) == 4.0
    with pytest.raises(ValueError):
        record_window_overlap_s(record, 0.0, float("nan"))


def test_contained_record_overlap_is_airtime() -> None:
    assert record_window_overlap_s(TxRecord(4.0, 0.1, 1, 7), 0.0, 100.0) == 0.1
    assert record_window_overlap_s(TxRecord(1.0, 0.1, 1, 7), 0.0, 100.0) == 0.1
    assert record_window_overlap_s(TxRecord(0.0, 0.1, 1, 7), 0.0, 100.0) == 0.1
    assert record_window_overlap_s(TxRecord(5.0, 3.7, 1, 7), 0.0, 100.0) == 3.7
    assert record_window_overlap_s(TxRecord(4.0, 0.1, 1, 7), 0.0, 4.05) == 0.04999999999999982
    assert record_window_overlap_s(TxRecord(50.0, 0.1, 1, 7), 0.0, 10.0) == 0.0


def test_window_used_airtime_s_rejects_non_finite_timestamp() -> None:
    assert window_used_airtime_s([TxRecord(0.0, 10.0, 16, 7)], 100.0, 3600.0) == 10.0
    assert window_used_airtime_s([], 100.0, 3600.0) == 0
    with pytest.raises(ValueError):
        window_used_airtime_s([TxRecord(float("nan"), 10.0, 16, 7)], 100.0, 3600.0)


def test_window_used_airtime_s_rejects_non_finite_now_s() -> None:
    records = [TxRecord(0.0, 10.0, 16, 7)]
    assert window_used_airtime_s(records, 5.0, 3600.0) == 5.0
    assert window_used_airtime_s(records, 100.0, 3600.0) == 10.0
    with pytest.raises(ValueError):
        window_used_airtime_s(records, float("nan"), 3600.0)


def test_prune_expired_records_rejects_non_finite_now_s() -> None:
    records = [TxRecord(0.0, 10.0, 16, 7)]
    assert len(prune_expired_records(records, 100.0, 3600.0)) == 1
    assert len(prune_expired_records(records, 100.0, 5.0)) == 0
    with pytest.raises(ValueError):
        prune_expired_records(records, float("nan"), 3600.0)


def test_prune_expired_records_rejects_non_finite_window_s() -> None:
    records = [TxRecord(0.0, 10.0, 16, 7)]
    assert len(prune_expired_records(records, 100.0, 3600.0)) == 1
    assert len(prune_expired_records(records, 100.0, 5.0)) == 0
    with pytest.raises(ValueError):
        prune_expired_records(records, 100.0, float("nan"))


def test_prune_expired_records_rejects_non_finite_timestamp() -> None:
    assert len(prune_expired_records([TxRecord(0.0, 10.0, 16, 7)], 100.0, 3600.0)) == 1
    with pytest.raises(ValueError):
        prune_expired_records([TxRecord(float("nan"), 10.0, 16, 7)], 100.0, 3600.0)


def test_estimate_next_available_s_rejects_non_finite_last_tx_end_s() -> None:
    cfg = DutyCycleConfig(
        duty_cycle_limit=1.0, window_s=3600.0, min_gap_s=1.0, max_payload_bytes=255
    )
    assert estimate_next_available_s([], 100.0, 0.05, cfg) == 100.0
    assert estimate_next_available_s([], 100.0, 0.05, cfg, last_tx_end_s=200.0) == 201.0
    with pytest.raises(ValueError):
        estimate_next_available_s([], 100.0, 0.05, cfg, last_tx_end_s=float("nan"))


def test_latest_tx_end_s_rejects_non_finite_timestamp() -> None:
    assert latest_tx_end_s([]) is None
    assert latest_tx_end_s([TxRecord(0.0, 10.0, 16, 7)]) == 10.0
    assert latest_tx_end_s([TxRecord(0.0, 10.0, 16, 7), TxRecord(20.0, 10.0, 16, 7)]) == 30.0
    with pytest.raises(ValueError):
        latest_tx_end_s([TxRecord(0.0, 10.0, 16, 7), TxRecord(float("nan"), 10.0, 16, 7)])


def test_window_used_airtime_s_rejects_non_finite_window_s() -> None:
    records = [TxRecord(0.0, 10.0, 16, 7)]
    assert window_used_airtime_s(records, 100.0, 3600.0) == 10.0
    assert window_used_airtime_s(records, 100.0, 5.0) == 0.0
    with pytest.raises(ValueError):
        window_used_airtime_s(records, 100.0, float("nan"))


def test_window_used_airtime_reports_equal_overlap() -> None:
    now_s = 100.0
    window_s = 100.0
    air = 0.1
    ten = tuple(
        TxRecord(timestamp_s=float(i), airtime_s=air, payload_bytes=1, sf=7) for i in range(10)
    )
    assert window_used_airtime_s(ten, now_s=now_s, window_s=window_s) == 1.0
    air37 = 3.7
    ten37 = tuple(
        TxRecord(timestamp_s=float(i), airtime_s=air37, payload_bytes=1, sf=7) for i in range(10)
    )
    assert window_used_airtime_s(ten37, now_s=now_s, window_s=window_s) == 37.0
    one = (TxRecord(timestamp_s=0.0, airtime_s=0.1, payload_bytes=1, sf=7),)
    assert window_used_airtime_s(one, now_s=now_s, window_s=window_s) == 0.1
    mixed = (
        TxRecord(timestamp_s=0.0, airtime_s=0.1, payload_bytes=1, sf=7),
        TxRecord(timestamp_s=1.0, airtime_s=0.2, payload_bytes=1, sf=7),
    )
    assert window_used_airtime_s(mixed, now_s=now_s, window_s=window_s) == 0.30000000000000004
    assert window_used_airtime_s((), now_s=now_s, window_s=window_s) == 0.0


def test_compute_time_on_air_s_rejects_non_finite_preamble_symbols() -> None:
    assert compute_time_on_air_s(LoRaModemParams()) == 0.051455999999999995
    with pytest.raises(ValueError):
        compute_time_on_air_s(LoRaModemParams(preamble_symbols=float("nan")))
    with pytest.raises(ValueError):
        validate_modem_params(LoRaModemParams(preamble_symbols=5))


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


def test_regulator_guards_radio_busy_and_min_gap() -> None:
    cfg = DutyCycleConfig(duty_cycle_limit=0.1, window_s=10.0, min_gap_s=0.2, max_payload_bytes=32, max_tx_airtime_s=0.1)
    reg = LoRaDutyCycleRegulator(cfg)
    pkt = LoRaModemParams(sf=7, bandwidth_hz=125_000.0, payload_bytes=10)
    assert reg.check_transmit(0.0, LoRaModemParams(payload_bytes=40)).reason == DutyDenialReason.PAYLOAD_TOO_LARGE
    assert reg.check_transmit(0.0, LoRaModemParams(sf=12, payload_bytes=20)).reason == DutyDenialReason.AIRTIME_TOO_LONG
    ok = reg.try_transmit(1.0, pkt)
    assert ok.allowed and ok.reason == DutyDenialReason.NONE
    busy = reg.check_transmit(1.01, pkt)
    assert not busy.allowed and busy.reason == DutyDenialReason.RADIO_BUSY
    assert math.isclose(busy.next_available_s, 1.0 + ok.airtime_s + 0.2, rel_tol=1e-9)
    gap = reg.check_transmit(1.0 + ok.airtime_s + 0.05, pkt)
    assert not gap.allowed and gap.reason == DutyDenialReason.MIN_GAP
    with pytest.raises(ValueError):
        reg.check_transmit(0.9, pkt)


def test_sliding_window_budget_and_exact_next_slot() -> None:
    pkt = LoRaModemParams(sf=7, bandwidth_hz=125_000.0, coding_rate=1, payload_bytes=10)
    toa = compute_airtime(pkt).total_airtime_s
    reg = LoRaDutyCycleRegulator(DutyCycleConfig(duty_cycle_limit=0.025, window_s=4.0))
    assert reg.try_transmit(0.0, pkt).allowed
    assert reg.try_transmit(1.0, pkt).allowed
    denied = reg.try_transmit(2.0, pkt)
    assert not denied.allowed and denied.reason == DutyDenialReason.BUDGET_EXHAUSTED
    assert math.isfinite(denied.next_available_s) and denied.wait_s > 0.0
    assert not reg.check_transmit(denied.next_available_s - 1e-4, pkt).allowed
    reopened = reg.try_transmit(denied.next_available_s, pkt)
    assert reopened.allowed and math.isclose(reopened.remaining_budget_s, toa, abs_tol=1e-9)
    final_status = reg.status(denied.next_available_s + 5.0)
    assert final_status.record_count == 0
    assert math.isclose(final_status.remaining_budget_s, 0.1, rel_tol=1e-9)


def test_min_gap_persists_after_last_frame_leaves_sliding_window() -> None:
    pkt = LoRaModemParams()
    reg = LoRaDutyCycleRegulator(
        DutyCycleConfig(duty_cycle_limit=1.0, window_s=1.0, min_gap_s=5.0)
    )
    first = reg.try_transmit(0.0, pkt)
    assert first.allowed
    expected_next = first.airtime_s + 5.0
    early = reg.check_transmit(0.5, pkt)
    assert not early.allowed and early.reason == DutyDenialReason.MIN_GAP
    assert math.isclose(early.next_available_s, expected_next, rel_tol=1e-9)
    after_window = reg.try_transmit(2.0, pkt)
    assert not after_window.allowed
    assert after_window.reason == DutyDenialReason.MIN_GAP
    assert math.isclose(after_window.next_available_s, expected_next, rel_tol=1e-9)
    assert reg.try_transmit(expected_next, pkt).allowed


def _implicit_ldro_params(payload_bytes: int) -> LoRaModemParams:
    return LoRaModemParams(
        payload_bytes=payload_bytes,
        explicit_header=False,
        crc_enabled=False,
        low_data_rate_optimize=True,
    )


def test_check_transmit_rejects_transmit_inside_minimum_gap_slop() -> None:
    params = LoRaModemParams()
    reg = LoRaDutyCycleRegulator(DutyCycleConfig(min_gap_s=1.0))
    first = reg.try_transmit(0.0, params)
    assert first.allowed
    assert first.airtime_s == 0.051455999999999995
    at_radio_end = reg.check_transmit(0.051455999999999995, params)
    assert not at_radio_end.allowed
    assert at_radio_end.reason == DutyDenialReason.MIN_GAP
    assert at_radio_end.wait_s == 1.0
    assert at_radio_end.next_available_s == 1.051456
    near_gap_end = reg.check_transmit(1.0514559999989996, params)
    assert not near_gap_end.allowed
    assert near_gap_end.reason == DutyDenialReason.MIN_GAP
    assert near_gap_end.wait_s == 1.000310945187266e-12
    assert near_gap_end.next_available_s == 1.051456
    with pytest.raises(ValueError, match="transmit time must be at or after the minimum gap"):
        reg.check_transmit(1.0514559999989999, params)
    allowed_at_gap_end = reg.check_transmit(1.051456, params)
    assert allowed_at_gap_end.allowed
    assert allowed_at_gap_end.reason == DutyDenialReason.NONE
    assert allowed_at_gap_end.wait_s == 0.0
    assert allowed_at_gap_end.next_available_s == 1.051456


def test_check_transmit_rejects_transmit_inside_radio_end_slop() -> None:
    params = LoRaModemParams()
    reg = LoRaDutyCycleRegulator()
    first = reg.try_transmit(0.0, params)
    assert first.allowed
    last_end = first.airtime_s
    assert last_end == 0.051455999999999995
    busy_at_start = reg.check_transmit(0.0, params)
    assert not busy_at_start.allowed
    assert busy_at_start.reason == DutyDenialReason.RADIO_BUSY
    assert busy_at_start.wait_s == last_end
    assert busy_at_start.next_available_s == last_end
    busy_near_end = reg.check_transmit(0.05145599999899999, params)
    assert not busy_near_end.allowed
    assert busy_near_end.reason == DutyDenialReason.RADIO_BUSY
    assert busy_near_end.wait_s == 1.0000056338554941e-12
    assert busy_near_end.next_available_s == last_end
    with pytest.raises(ValueError, match="transmit time must be at or after the radio end"):
        reg.check_transmit(0.051455999998999996, params)
    allowed_at_end = reg.check_transmit(0.051455999999999995, params)
    assert allowed_at_end.allowed
    assert allowed_at_end.reason == DutyDenialReason.NONE
    assert allowed_at_end.wait_s == 0.0
    assert allowed_at_end.next_available_s == 0.051455999999999995


def test_check_transmit_rejects_airtime_inside_configured_max_slop() -> None:
    params = LoRaModemParams()
    airtime_s = compute_time_on_air_s(params)
    assert airtime_s == 0.051455999999999995
    allowed_cases = (1.0, airtime_s)
    for mx in allowed_cases:
        decision = LoRaDutyCycleRegulator(DutyCycleConfig(max_tx_airtime_s=mx)).check_transmit(0.0, params)
        assert decision.allowed
        assert decision.reason == DutyDenialReason.NONE
        assert decision.wait_s == 0.0
        assert decision.next_available_s == 0.0
    with pytest.raises(ValueError, match="airtime must not exceed the configured maximum"):
        LoRaDutyCycleRegulator(DutyCycleConfig(max_tx_airtime_s=0.051455999998999996)).check_transmit(0.0, params)
    denied = LoRaDutyCycleRegulator(DutyCycleConfig(max_tx_airtime_s=0.05145599999899999)).check_transmit(0.0, params)
    assert not denied.allowed
    assert denied.reason == DutyDenialReason.AIRTIME_TOO_LONG
    assert denied.wait_s == math.inf
    assert denied.next_available_s == math.inf


def test_estimate_next_available_s_rejects_airtime_inside_duty_slop() -> None:
    cfg = DutyCycleConfig()
    assert estimate_next_available_s([], 0.0, 1.0, cfg) == 0.0
    assert estimate_next_available_s([], 0.0, 36.0, cfg) == 0.0
    with pytest.raises(ValueError, match="airtime must not exceed the duty budget"):
        estimate_next_available_s([], 0.0, 36.000000000001, cfg)
    assert estimate_next_available_s([], 0.0, 36.00000000000101, cfg) == math.inf


def test_estimate_next_available_s_rejects_window_airtime_inside_target_slop() -> None:
    a = compute_time_on_air_s(LoRaModemParams())
    assert a == 0.051455999999999995
    records = [TxRecord(0.0, a, 16, 7)]
    assert estimate_next_available_s(records, a, a, DutyCycleConfig(duty_cycle_limit=1.0, window_s=1.0, min_gap_s=0.0)) == 0.051455999999999995
    assert (
        estimate_next_available_s(
            records, a, a, DutyCycleConfig(duty_cycle_limit=0.10291199999999999, window_s=1.0, min_gap_s=0.0)
        )
        == 0.051455999999999995
    )
    with pytest.raises(ValueError, match="window airtime must not exceed the duty target"):
        estimate_next_available_s(
            records, a, a, DutyCycleConfig(duty_cycle_limit=0.102911999999, window_s=1.0, min_gap_s=0.0)
        )
    assert (
        estimate_next_available_s(
            records, a, a, DutyCycleConfig(duty_cycle_limit=0.10291199999899998, window_s=1.0, min_gap_s=0.0)
        )
        == 1.000000000001
    )


def test_compute_airtime_rejects_negative_payload_blocks() -> None:
    one = compute_airtime(_implicit_ldro_params(1))
    assert one.payload_symbols == 8
    assert one.total_airtime_s == pytest.approx(0.020735999999999997)
    three = compute_airtime(_implicit_ldro_params(3))
    assert three.payload_symbols == 13
    assert three.total_airtime_s == pytest.approx(0.025855999999999997)
    with pytest.raises(ValueError, match="payload symbol blocks must be at least 0"):
        compute_airtime(_implicit_ldro_params(0))


def test_check_transmit_rejects_used_airtime_inside_duty_slop() -> None:
    params = LoRaModemParams()
    airtime_s = compute_time_on_air_s(params)
    assert airtime_s == 0.051455999999999995
    two_airtime_s = 0.10291199999999999

    def second_decision(budget: float):
        cfg = DutyCycleConfig(duty_cycle_limit=budget, window_s=1.0)
        reg = LoRaDutyCycleRegulator(cfg)
        first = reg.try_transmit(0.0, params)
        assert first.allowed
        return reg.check_transmit(first.airtime_s, params)

    for budget in (1.0, two_airtime_s):
        decision = second_decision(budget)
        assert decision.allowed
        assert decision.reason == DutyDenialReason.NONE
        assert decision.wait_s == 0.0
        assert decision.next_available_s == airtime_s

    reg = LoRaDutyCycleRegulator(DutyCycleConfig(duty_cycle_limit=0.10291199999899998, window_s=1.0))
    first = reg.try_transmit(0.0, params)
    assert first.allowed
    with pytest.raises(ValueError, match="used airtime must not exceed the duty budget"):
        reg.check_transmit(first.airtime_s, params)

    denied = second_decision(0.10291199999899997)
    assert not denied.allowed
    assert denied.reason == DutyDenialReason.BUDGET_EXHAUSTED
    assert denied.wait_s == 0.9485440000010001
    assert denied.next_available_s == 1.000000000001
