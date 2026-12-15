"""Tests for thermal updraft detector and soaring controller."""

import math

import pytest

from swarm_net.thermal_soar import (
    SoarMode,
    SoaringController,
    ThermalDetector,
    ThermalSample,
)


def test_detector_ignores_weak_lift() -> None:
    detector = ThermalDetector(min_lift_mps=1.0, window=4)
    core = detector.update(ThermalSample(0.0, 0.0, 100.0, 0.4, 15.0))
    assert core is None


def test_detector_estimates_weighted_core() -> None:
    detector = ThermalDetector(min_lift_mps=0.5, window=4)
    detector.update(ThermalSample(0.0, 0.0, 120.0, 1.0, 15.0))
    core = detector.update(ThermalSample(30.0, 60.0, 125.0, 3.0, 15.0))
    assert core is not None
    assert core.x == pytest.approx(22.5)
    assert core.y == pytest.approx(45.0)
    assert core.strength_mps == pytest.approx(2.0)
    assert core.confidence == pytest.approx(0.5)


def test_soaring_controller_modes_and_energy_saving() -> None:
    ctrl = SoaringController(cruise_throttle=0.7, soar_throttle=0.1, max_altitude_m=300.0)
    cruise_cmd = ctrl.step(ThermalSample(0.0, 0.0, 150.0, 0.1, 14.0))
    assert cruise_cmd.mode == SoarMode.CRUISE
    assert cruise_cmd.throttle == pytest.approx(0.7)
    assert cruise_cmd.turn_rate_rad_s == 0.0

    soar_cmd = ctrl.step(ThermalSample(10.0, 20.0, 160.0, 2.2, 14.0))
    assert soar_cmd.mode == SoarMode.THERMAL_ORBIT
    assert soar_cmd.throttle == pytest.approx(0.1)
    assert soar_cmd.turn_rate_rad_s > 0.0
    assert soar_cmd.target_x == pytest.approx(10.0)

    exit_cmd = ctrl.step(ThermalSample(10.0, 20.0, 310.0, 2.2, 14.0))
    assert exit_cmd.mode == SoarMode.CRUISE
    assert exit_cmd.throttle == pytest.approx(0.7)


@pytest.mark.parametrize("bad_min_lift", [0.0, -1.0, float("nan"), float("inf"), float("-inf")])
def test_detector_rejects_non_positive_or_non_finite_min_lift(bad_min_lift: float) -> None:
    with pytest.raises(ValueError, match="min_lift_mps"):
        ThermalDetector(min_lift_mps=bad_min_lift, window=4)


@pytest.mark.parametrize(
    "sample",
    [
        ThermalSample(x=math.nan, y=0.0, altitude_m=100.0, vertical_speed_mps=1.5, airspeed_mps=12.0),
        ThermalSample(x=0.0, y=math.inf, altitude_m=100.0, vertical_speed_mps=1.5, airspeed_mps=12.0),
        ThermalSample(x=0.0, y=0.0, altitude_m=100.0, vertical_speed_mps=math.inf, airspeed_mps=12.0),
        ThermalSample(x=0.0, y=0.0, altitude_m=math.nan, vertical_speed_mps=1.5, airspeed_mps=12.0),
        ThermalSample(x=0.0, y=0.0, altitude_m=100.0, vertical_speed_mps=1.5, airspeed_mps=math.nan),
    ],
)
def test_non_finite_telemetry_rejected(sample: ThermalSample) -> None:
    detector = ThermalDetector()
    with pytest.raises(ValueError, match="finite"):
        detector.update(sample)
    controller = SoaringController()
    with pytest.raises(ValueError, match="finite"):
        controller.step(sample)


def test_max_altitude_rejects_nan_and_keeps_cruise_at_ceiling() -> None:
    sample = ThermalSample(x=0.0, y=0.0, altitude_m=500.0, vertical_speed_mps=1.0, airspeed_mps=35.0)
    command = SoaringController(max_altitude_m=400.0).step(sample)
    assert command.mode == SoarMode.CRUISE
    with pytest.raises(ValueError):
        SoaringController(max_altitude_m=float("nan"))


def test_soar_throttle_rejects_nan_and_keeps_finite_orbit() -> None:
    sample = ThermalSample(x=0.0, y=0.0, altitude_m=100.0, vertical_speed_mps=1.0, airspeed_mps=35.0)
    command = SoaringController(soar_throttle=0.15).step(sample)
    assert command.mode == SoarMode.THERMAL_ORBIT
    assert command.throttle == pytest.approx(0.15)
    with pytest.raises(ValueError):
        SoaringController(soar_throttle=float("nan"))


def test_cruise_throttle_rejects_nan_and_keeps_finite_cruise() -> None:
    sample = ThermalSample(x=0.0, y=0.0, altitude_m=500.0, vertical_speed_mps=0.0, airspeed_mps=35.0)
    command = SoaringController(cruise_throttle=0.65).step(sample)
    assert command.mode == SoarMode.CRUISE
    assert command.throttle == pytest.approx(0.65)
    with pytest.raises(ValueError):
        SoaringController(cruise_throttle=float("nan"))


def test_orbit_radius_rejects_nan_and_keeps_finite_turn_rate() -> None:
    sample = ThermalSample(x=0.0, y=0.0, altitude_m=100.0, vertical_speed_mps=1.0, airspeed_mps=35.0)
    command = SoaringController(orbit_radius_m=35.0).step(sample)
    assert command.mode == SoarMode.THERMAL_ORBIT
    assert command.turn_rate_rad_s == pytest.approx(1.0)
    with pytest.raises(ValueError):
        SoaringController(orbit_radius_m=float("nan"))


def test_update_reports_equal_lift_strength() -> None:
    def feed(speed: float, count: int) -> float:
        detector = ThermalDetector(min_lift_mps=0.05, window=10)
        core = None
        for _ in range(count):
            core = detector.update(
                ThermalSample(x=0.0, y=0.0, altitude_m=0.0, vertical_speed_mps=speed, airspeed_mps=1.0)
            )
        assert core is not None
        return core.strength_mps

    assert feed(0.1, 10) == 0.1
    assert feed(3.7, 10) == 3.7
    assert feed(0.1, 1) == 0.1

    detector = ThermalDetector(min_lift_mps=0.05, window=10)
    detector.update(ThermalSample(x=0.0, y=0.0, altitude_m=0.0, vertical_speed_mps=0.1, airspeed_mps=1.0))
    core = detector.update(
        ThermalSample(x=0.0, y=0.0, altitude_m=0.0, vertical_speed_mps=0.2, airspeed_mps=1.0)
    )
    assert core is not None
    assert core.strength_mps == 0.15000000000000002


def test_update_reports_equal_sample_x() -> None:
    def feed(x: float, count: int) -> float:
        detector = ThermalDetector(min_lift_mps=0.05, window=10)
        core = None
        for _ in range(count):
            core = detector.update(
                ThermalSample(x=x, y=0.0, altitude_m=0.0, vertical_speed_mps=0.1, airspeed_mps=1.0)
            )
        assert core is not None
        return core.x

    assert feed(0.1, 10) == 0.1
    assert feed(3.7, 10) == 3.7
    assert feed(0.1, 1) == 0.1

    detector = ThermalDetector(min_lift_mps=0.05, window=10)
    detector.update(ThermalSample(x=0.1, y=0.0, altitude_m=0.0, vertical_speed_mps=0.1, airspeed_mps=1.0))
    core = detector.update(
        ThermalSample(x=0.2, y=0.0, altitude_m=0.0, vertical_speed_mps=0.1, airspeed_mps=1.0)
    )
    assert core is not None
    assert core.x == 0.15000000000000002


def test_update_reports_equal_sample_y() -> None:
    def feed(y: float, count: int) -> float:
        detector = ThermalDetector(min_lift_mps=0.05, window=10)
        core = None
        for _ in range(count):
            core = detector.update(
                ThermalSample(x=0.0, y=y, altitude_m=0.0, vertical_speed_mps=0.1, airspeed_mps=1.0)
            )
        assert core is not None
        return core.y

    assert feed(0.1, 10) == 0.1
    assert feed(3.7, 10) == 3.7
    assert feed(0.1, 1) == 0.1

    detector = ThermalDetector(min_lift_mps=0.05, window=10)
    detector.update(ThermalSample(x=0.0, y=0.1, altitude_m=0.0, vertical_speed_mps=0.1, airspeed_mps=1.0))
    core = detector.update(
        ThermalSample(x=0.0, y=0.2, altitude_m=0.0, vertical_speed_mps=0.1, airspeed_mps=1.0)
    )
    assert core is not None
    assert core.y == 0.15000000000000002


def test_equal_lift_east_centroid_stays_exact() -> None:
    detector = ThermalDetector(min_lift_mps=0.05, window=10)
    core = None
    for x in range(10):
        core = detector.update(
            ThermalSample(x=float(x), y=0.0, altitude_m=10.0, vertical_speed_mps=0.1, airspeed_mps=12.0)
        )
    assert core is not None
    assert core.x == 4.5
    assert core.y == 0.0
    assert core.strength_mps == 0.1

    detector = ThermalDetector(min_lift_mps=0.05, window=10)
    core = None
    for x in range(10):
        core = detector.update(
            ThermalSample(
                x=float(x),
                y=float(x),
                altitude_m=10.0,
                vertical_speed_mps=0.5,
                airspeed_mps=12.0,
            )
        )
    assert core is not None
    assert core.x == 4.5
    assert core.y == 4.5
    assert core.strength_mps == 0.5

    detector = ThermalDetector(min_lift_mps=0.05, window=2)
    detector.update(ThermalSample(x=0.0, y=0.0, altitude_m=10.0, vertical_speed_mps=0.1, airspeed_mps=12.0))
    core = detector.update(
        ThermalSample(x=1.0, y=2.0, altitude_m=10.0, vertical_speed_mps=0.2, airspeed_mps=12.0)
    )
    assert core is not None
    assert core.x == 0.6666666666666666
    assert core.y == 1.3333333333333333
    assert core.strength_mps == 0.15000000000000002


def test_equal_lift_north_centroid_stays_exact() -> None:
    detector = ThermalDetector(min_lift_mps=0.05, window=10)
    core = None
    for y in range(10):
        core = detector.update(
            ThermalSample(x=0.0, y=float(y), altitude_m=10.0, vertical_speed_mps=0.1, airspeed_mps=12.0)
        )
    assert core is not None
    assert core.x == 0.0
    assert core.y == 4.5
    assert core.strength_mps == 0.1

    detector = ThermalDetector(min_lift_mps=0.05, window=10)
    core = None
    for x in range(10):
        core = detector.update(
            ThermalSample(
                x=float(x),
                y=float(x),
                altitude_m=10.0,
                vertical_speed_mps=0.5,
                airspeed_mps=12.0,
            )
        )
    assert core is not None
    assert core.x == 4.5
    assert core.y == 4.5
    assert core.strength_mps == 0.5

    detector = ThermalDetector(min_lift_mps=0.05, window=2)
    detector.update(ThermalSample(x=0.0, y=0.0, altitude_m=10.0, vertical_speed_mps=0.1, airspeed_mps=12.0))
    core = detector.update(
        ThermalSample(x=1.0, y=2.0, altitude_m=10.0, vertical_speed_mps=0.2, airspeed_mps=12.0)
    )
    assert core is not None
    assert core.x == 0.6666666666666666
    assert core.y == 1.3333333333333333
    assert core.strength_mps == 0.15000000000000002


def test_rejects_non_finite_window_and_keeps_two_samples() -> None:
    with pytest.raises(ValueError, match="window must be finite"):
        ThermalDetector(window=float("nan"))
    detector = ThermalDetector(window=2)
    for index in range(4):
        detector.update(ThermalSample(float(index), 0.0, 100.0, 2.0, 12.0))
    assert len(detector._samples) == 2
    assert detector.window == 2
