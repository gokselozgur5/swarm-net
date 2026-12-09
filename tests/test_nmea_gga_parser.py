"""Unit tests for NMEA-0183 GGA sentence checksum verifier and parser."""

import pytest

from swarm_net.nmea_gga_parser import NmeaError, ddmm_to_decimal_deg, parse_nmea_gga


def test_parse_valid_gpgga():
    sentence = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47"
    fix = parse_nmea_gga(sentence)
    assert fix.utc_time == "123519"
    assert fix.latitude_deg == pytest.approx(48.1173, abs=1e-4)
    assert fix.longitude_deg == pytest.approx(11.516667, abs=1e-4)
    assert fix.fix_quality == 1
    assert fix.satellites == 8
    assert fix.hdop == pytest.approx(0.9)
    assert fix.altitude_m == pytest.approx(545.4)


def test_rejects_bad_checksum_and_framing():
    bad_csum = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*48"
    with pytest.raises(NmeaError, match="checksum mismatch"):
        parse_nmea_gga(bad_csum)
    with pytest.raises(NmeaError, match="malformed"):
        parse_nmea_gga("GPGGA,123519*47")


def test_rejects_bad_hemisphere_and_minutes():
    with pytest.raises(NmeaError, match="hemisphere"):
        ddmm_to_decimal_deg("4807.038", "X")
    with pytest.raises(NmeaError, match="minutes"):
        ddmm_to_decimal_deg("4865.000", "N")
