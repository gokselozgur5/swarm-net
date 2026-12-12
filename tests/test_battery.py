"""Unit tests for LiPo battery discharge, RTH threshold, and flight time estimator."""

import math

import pytest

from swarm_net.battery import BatteryConfig, BatteryModel, lipo_cell_voltage


def test_lipo_cell_voltage_monotonic() -> None:
    cfg = BatteryConfig()
    v_full = lipo_cell_voltage(1.0, cfg)
    v_mid = lipo_cell_voltage(0.5, cfg)
    v_low = lipo_cell_voltage(0.1, cfg)
    v_empty = lipo_cell_voltage(0.0, cfg)
    assert v_full == pytest.approx(cfg.cell_full_v)
    assert v_empty == pytest.approx(cfg.cell_empty_v)
    assert v_full > v_mid > v_low > v_empty


def test_battery_step_discharge_and_clamp() -> None:
    cfg = BatteryConfig(capacity_mah=1000.0, cells=4, hover_current_a=10.0)
    bat = BatteryModel(cfg)
    state = bat.step(180.0)
    assert state.consumed_mah == pytest.approx(500.0)
    assert state.soc == pytest.approx(0.5)
    assert state.elapsed_s == pytest.approx(180.0)
    bat.step(600.0)
    assert bat.state.soc == pytest.approx(0.0)
    assert bat.state.consumed_mah == pytest.approx(1000.0)


def test_remaining_flight_time_and_rth_threshold() -> None:
    cfg = BatteryConfig(
        capacity_mah=3600.0,
        hover_current_a=3.6,
        rth_soc_threshold=0.25,
        reserve_soc=0.10,
    )
    bat = BatteryModel(cfg)
    assert bat.remaining_flight_time_s() == pytest.approx(3240.0)
    assert not bat.should_rth(return_time_s=600.0)
    bat.step(2700.0)
    assert bat.state.soc == pytest.approx(0.25)
    assert bat.should_rth()
    assert bat.remaining_flight_time_s() == pytest.approx(540.0)


@pytest.mark.parametrize("return_time,current,expected", [
    (1439.0, None, False), (None, None, True), (2000.0, None, True),
    (1000.0, None, False), (1000.0, 7.2, True),
])
def test_return_time_guard_above_charge_threshold(return_time, current, expected):
    cfg = BatteryConfig(capacity_mah=3600.0, hover_current_a=3.6,
                        rth_soc_threshold=0.25, reserve_soc=0.10)
    battery = BatteryModel(cfg)
    battery.step(1800.0)
    assert battery.state.soc > cfg.rth_soc_threshold
    if return_time is None:
        return_time = battery.remaining_flight_time_s(current)
    assert battery.should_rth(return_time_s=return_time, current_a=current) is expected


def test_non_finite_inputs_raise_value_error():
    import pytest

    cfg = BatteryConfig()
    battery = BatteryModel(cfg)
    for bad in (float("nan"), float("inf"), float("-inf")):
        with pytest.raises(ValueError):
            lipo_cell_voltage(bad, cfg)
        with pytest.raises(ValueError):
            battery.step(bad)
        with pytest.raises(ValueError):
            battery.step(1.0, current_a=bad)


def test_should_rth_rejects_non_finite_soc() -> None:
    battery = BatteryModel()
    battery.state.soc = float("nan")
    with pytest.raises(ValueError):
        battery.should_rth()
    battery.state.soc = 0.2
    assert battery.should_rth() is True
    battery.state.soc = 0.5
    assert battery.should_rth() is False


def test_should_rth_rejects_non_finite_return_time() -> None:
    battery = BatteryModel()
    with pytest.raises(ValueError):
        battery.should_rth(float("nan"))
    assert battery.should_rth(1e9) is True
    assert battery.should_rth(1.0) is False


def test_remaining_flight_time_rejects_non_finite_current() -> None:
    battery = BatteryModel()
    with pytest.raises(ValueError):
        battery.remaining_flight_time_s(float("nan"))
    assert battery.remaining_flight_time_s() == pytest.approx(936.0)


def test_remaining_flight_time_rejects_non_finite_capacity() -> None:
    battery = BatteryModel(BatteryConfig(capacity_mah=float("nan")))
    with pytest.raises(ValueError):
        battery.remaining_flight_time_s()
    assert BatteryModel().remaining_flight_time_s() == pytest.approx(936.0)


def test_remaining_flight_time_rejects_non_finite_reserve() -> None:
    battery = BatteryModel(BatteryConfig(reserve_soc=float("nan")))
    with pytest.raises(ValueError):
        battery.remaining_flight_time_s()
    assert BatteryModel(BatteryConfig()).remaining_flight_time_s() == pytest.approx(936.0)


def test_step_rejects_non_finite_capacity() -> None:
    battery = BatteryModel(BatteryConfig(capacity_mah=float("nan")))
    with pytest.raises(ValueError):
        battery.step(1.0, 18.0)
    state = BatteryModel(BatteryConfig()).step(1.0, 18.0)
    assert state.soc == 0.9990384615384615


def test_step_rejects_non_finite_hover_current() -> None:
    battery = BatteryModel(BatteryConfig(hover_current_a=float("nan")))
    with pytest.raises(ValueError):
        battery.step(1.0)
    state = BatteryModel(BatteryConfig()).step(1.0)
    assert state.soc == 0.9990384615384615


def test_should_rth_rejects_non_finite_threshold() -> None:
    battery = BatteryModel(BatteryConfig(rth_soc_threshold=float("nan")))
    battery.state.soc = 0.0
    with pytest.raises(ValueError):
        battery.should_rth()
    battery = BatteryModel(BatteryConfig(rth_soc_threshold=0.25))
    battery.state.soc = 0.0
    assert battery.should_rth() is True
    battery = BatteryModel()
    battery.state.soc = 1.0
    assert battery.should_rth() is False


def test_step_rejects_non_finite_cells() -> None:
    battery = BatteryModel(BatteryConfig(cells=float("nan")))
    with pytest.raises(ValueError, match="cells must be finite"):
        battery.step(1.0, 0.0)
    state = BatteryModel(BatteryConfig()).step(1.0, 0.0)
    assert state.voltage_v == 16.8


def test_lipo_cell_voltage_rejects_non_finite_cell_full_v() -> None:
    cfg = BatteryConfig(cell_full_v=float("nan"))
    with pytest.raises(ValueError, match="cell_full_v must be finite"):
        lipo_cell_voltage(1.0, cfg)
    state = BatteryModel(BatteryConfig()).step(1.0, 0.0)
    assert state.voltage_v == 16.8


def test_lipo_cell_voltage_rejects_non_finite_cell_nominal_v() -> None:
    cfg = BatteryConfig(cell_nominal_v=float("nan"))
    with pytest.raises(ValueError, match="cell_nominal_v must be finite"):
        lipo_cell_voltage(1.0, cfg)
    state = BatteryModel(BatteryConfig()).step(1.0, 0.0)
    assert state.voltage_v == 16.8


def test_lipo_cell_voltage_rejects_non_finite_cell_empty_v() -> None:
    cfg = BatteryConfig(cell_empty_v=float("nan"))
    with pytest.raises(ValueError, match="cell_empty_v must be finite"):
        lipo_cell_voltage(0.0, cfg)
    assert lipo_cell_voltage(0.0, BatteryConfig()) == 3.3


def test_step_rejects_negative_current() -> None:
    state = BatteryModel(BatteryConfig()).step(1.0, 1.0)
    assert state.soc == pytest.approx(0.9999465811965812)
    assert state.consumed_mah == pytest.approx(0.2777777777777778)
    assert state.voltage_v == pytest.approx(16.799866452991452)
    state = BatteryModel(BatteryConfig()).step(1.0, 0.0)
    assert state.soc == pytest.approx(1.0)
    assert state.consumed_mah == pytest.approx(0.0)
    assert state.voltage_v == pytest.approx(16.8)
    with pytest.raises(ValueError, match="current_a must be non-negative"):
        BatteryModel(BatteryConfig()).step(1.0, -1.0)


def test_remaining_flight_time_rejects_negative_current() -> None:
    assert BatteryModel(BatteryConfig()).remaining_flight_time_s(1.0) == 16848.0
    assert BatteryModel(BatteryConfig()).remaining_flight_time_s(0.0) == math.inf
    with pytest.raises(ValueError, match="current_a must be non-negative"):
        BatteryModel(BatteryConfig()).remaining_flight_time_s(-1.0)


def test_remaining_flight_time_rejects_soc_below_reserve() -> None:
    battery = BatteryModel(BatteryConfig())
    battery.state.soc = 0.2
    assert battery.remaining_flight_time_s(1.0) == 1872.0
    battery.state.soc = 0.1
    assert battery.remaining_flight_time_s(1.0) == 0.0
    battery.state.soc = 0.05
    with pytest.raises(ValueError, match="soc must be at least reserve_soc"):
        battery.remaining_flight_time_s(1.0)


def test_should_rth_rejects_negative_return_time() -> None:
    battery = BatteryModel()
    assert battery.should_rth(1.0) is False
    assert battery.should_rth(0.0) is False
    assert battery.should_rth(1e9) is True
    with pytest.raises(ValueError, match="return_time_s must be non-negative"):
        battery.should_rth(-1.0)
