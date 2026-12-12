"""Unit tests for GPS 10-bit week rollover resolver and UTC converter."""

import pytest

from swarm_net.gnss_week_rollover import (
    GPS_EPOCH_UNIX_SEC,
    SECONDS_PER_WEEK,
    GnssRolloverConfig,
    gps_to_utc_unix_sec,
    resolve_gps_week,
    validate_gnss_inputs,
)


def test_resolve_gps_week_rollover():
    assert resolve_gps_week(250, 2295) == 2298
    assert resolve_gps_week(0, 2048) == 2048
    assert resolve_gps_week(10, 2060) == 3082


def test_gps_to_utc_unix_sec():
    cfg = GnssRolloverConfig(reference_week=2048, leap_seconds=18)
    utc = gps_to_utc_unix_sec(0, 100.5, cfg)
    expected = float(GPS_EPOCH_UNIX_SEC + 2048 * SECONDS_PER_WEEK) + 100.5 - 18.0
    assert utc == pytest.approx(expected)


def test_nan_week_raises_and_known_epochs_stay_locked():
    assert resolve_gps_week(100, 2295) == 3172
    assert gps_to_utc_unix_sec(2295, 0.0) == 1703980782.0
    with pytest.raises(ValueError):
        resolve_gps_week(float("nan"), 2295)


def test_nan_leap_seconds_raises_and_known_epoch_stays_locked():
    assert gps_to_utc_unix_sec(2295, 0.0) == 1703980782.0
    with pytest.raises(ValueError, match="leap_seconds"):
        gps_to_utc_unix_sec(
            2295, 0.0, GnssRolloverConfig(leap_seconds=float("nan"))
        )


def test_nan_reference_week_raises_and_known_epoch_stays_locked():
    assert resolve_gps_week(100, 2295) == 3172
    with pytest.raises(ValueError, match="reference_week"):
        resolve_gps_week(100, float("nan"))
    with pytest.raises(ValueError, match="reference_week"):
        validate_gnss_inputs(
            100, 0.0, GnssRolloverConfig(reference_week=float("nan"))
        )


def test_rejects_invalid_inputs():
    cfg = GnssRolloverConfig()
    with pytest.raises(ValueError, match="week"):
        validate_gnss_inputs(-1, 0.0, cfg)
    with pytest.raises(ValueError, match="tow_sec"):
        validate_gnss_inputs(10, -0.1, cfg)
    with pytest.raises(ValueError, match="tow_sec"):
        validate_gnss_inputs(10, float(SECONDS_PER_WEEK), cfg)
    with pytest.raises(ValueError, match="reference_week"):
        validate_gnss_inputs(10, 0.0, GnssRolloverConfig(reference_week=-1))
