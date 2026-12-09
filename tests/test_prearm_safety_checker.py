import math
import pytest

from swarm_net.prearm_safety_checker import (
    BIT_BATTERY,
    BIT_GPS,
    BIT_IMU,
    BIT_THROTTLE,
    BIT_TILT,
    PrearmConfig,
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
