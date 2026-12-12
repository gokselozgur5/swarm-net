import math
import pytest

from swarm_net.prearm_safety_checker import (
    BIT_BATTERY,
    BIT_GPS,
    BIT_IMU,
    BIT_THROTTLE,
    BIT_TILT,
    PrearmConfig,
    PrearmReport,
    PrearmTelemetry,
    check_prearm,
)


def _healthy() -> PrearmTelemetry:
    return PrearmTelemetry(
        battery_v=16.2,
        gps_fix_type=3,
        hdop=1.1,
        imu_calibrated=True,
        rc_throttle=0.0,
        tilt_deg=2.5,
    )


def test_all_checks_pass() -> None:
    rep = check_prearm(PrearmConfig(), _healthy())
    assert rep.passed is True
    assert rep.bitmask == 0
    assert rep.reasons == []


def test_multi_blocker_bitmask_and_reasons() -> None:
    t = PrearmTelemetry(
        battery_v=13.5,
        gps_fix_type=2,
        hdop=3.0,
        imu_calibrated=False,
        rc_throttle=0.2,
        tilt_deg=-20.0,
    )
    rep = check_prearm(PrearmConfig(), t)
    assert rep.passed is False
    assert rep.bitmask == (BIT_BATTERY | BIT_GPS | BIT_IMU | BIT_THROTTLE | BIT_TILT)
    assert len(rep.reasons) == 5


def test_invalid_config_rejected() -> None:
    with pytest.raises(ValueError, match="max_hdop"):
        check_prearm(PrearmConfig(max_hdop=math.nan), _healthy())


def _gps_case(fix_type: float) -> PrearmTelemetry:
    return PrearmTelemetry(
        battery_v=15.0,
        gps_fix_type=fix_type,
        hdop=1.0,
        imu_calibrated=True,
        rc_throttle=0.0,
        tilt_deg=0.0,
    )


def test_gps_fix_type_finite_gate() -> None:
    passed = check_prearm(PrearmConfig(), _gps_case(3))
    assert passed == PrearmReport(passed=True, bitmask=0, reasons=[])
    weak = check_prearm(PrearmConfig(), _gps_case(1))
    assert weak.passed is False
    assert weak.bitmask == BIT_GPS
    assert weak.reasons == ["gps_unhealthy"]
    nan_fix = check_prearm(PrearmConfig(), _gps_case(float("nan")))
    assert nan_fix.passed is False
    assert nan_fix.bitmask == 2
    assert nan_fix.reasons == ["gps_unhealthy"]


def test_non_finite_telemetry_blocked() -> None:
    t = PrearmTelemetry(
        battery_v=math.nan,
        gps_fix_type=3,
        hdop=1.1,
        imu_calibrated=True,
        rc_throttle=0.0,
        tilt_deg=math.inf,
    )
    rep = check_prearm(PrearmConfig(), t)
    assert rep.bitmask == (BIT_BATTERY | BIT_TILT)
