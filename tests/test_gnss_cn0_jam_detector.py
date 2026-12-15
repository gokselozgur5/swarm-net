import math
import pytest

from swarm_net.gnss_cn0_jam_detector import (
    GnssCn0Config,
    GnssCn0JamDetector,
    JamSeverity,
)


def test_rejects_invalid_config_and_inputs() -> None:
    with pytest.raises(ValueError):
        GnssCn0JamDetector(GnssCn0Config(window_size=0))

    det = GnssCn0JamDetector()
    with pytest.raises(ValueError):
        det.evaluate([], 30.0)
    with pytest.raises(ValueError):
        det.evaluate([math.nan, 42.0], 30.0)
    with pytest.raises(ValueError):
        det.evaluate([42.0] * 6, math.inf)


def test_detects_jamming_and_freezes_baseline() -> None:
    det = GnssCn0JamDetector()
    assert det.evaluate([45.0] * 6, 35.0).severity is JamSeverity.CLEAR
    assert det.evaluate([38.0] * 6, 34.0).severity is JamSeverity.SUSPECT
    assert det.evaluate([38.0] * 6, 30.0).severity is JamSeverity.JAMMED

    crit = det.evaluate([31.0] * 6, 29.0)
    assert crit.severity is JamSeverity.CRITICAL
    assert crit.baseline_cn0_db_hz == pytest.approx(45.0)


def test_evaluate_reports_equal_satellite_cn0() -> None:
    det = GnssCn0JamDetector()
    assert det.evaluate([0.1] * 10, 0.0).baseline_cn0_db_hz == 0.1

    det = GnssCn0JamDetector()
    assert det.evaluate([3.7] * 10, 0.0).baseline_cn0_db_hz == 3.7

    det = GnssCn0JamDetector()
    assert det.evaluate([0.1], 0.0).baseline_cn0_db_hz == 0.1

    det = GnssCn0JamDetector()
    assert det.evaluate([0.1, 0.2], 0.0).baseline_cn0_db_hz == 0.15000000000000002


def test_window_baseline_reports_equal_cn0() -> None:
    cfg = GnssCn0Config(min_sats=1)
    det = GnssCn0JamDetector(cfg)
    for _ in range(10):
        det.evaluate([0.1], 0.0)
    assert det.evaluate([2.0], 0.0).baseline_cn0_db_hz == 0.1

    det = GnssCn0JamDetector(cfg)
    for _ in range(10):
        det.evaluate([3.7], 0.0)
    assert det.evaluate([2.0], 0.0).baseline_cn0_db_hz == 3.7

    det = GnssCn0JamDetector(cfg)
    det.evaluate([0.1], 0.0)
    det.evaluate([0.2], 0.0)
    assert det.evaluate([1.0], 0.0).baseline_cn0_db_hz == 0.15000000000000002


def test_window_baseline_reports_equal_agc() -> None:
    cfg = GnssCn0Config(min_sats=1)
    det = GnssCn0JamDetector(cfg)
    for _ in range(10):
        det.evaluate([40.0], 0.1)
    assert det.evaluate([40.0], 5.0).baseline_agc_db == 0.1

    det = GnssCn0JamDetector(cfg)
    for _ in range(10):
        det.evaluate([40.0], 3.7)
    assert det.evaluate([40.0], 5.0).baseline_agc_db == 3.7

    det = GnssCn0JamDetector(cfg)
    det.evaluate([40.0], 0.1)
    det.evaluate([40.0], 0.2)
    assert det.evaluate([40.0], 1.0).baseline_agc_db == 0.15000000000000002
