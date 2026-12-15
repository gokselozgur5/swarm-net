import math
import pytest

from swarm_net.wind_gust_detector import WindGustConfig, WindGustDetector, WindGustStatus


def test_rejects_invalid_config_and_samples() -> None:
    with pytest.raises(ValueError):
        WindGustDetector(WindGustConfig(window_size=0))
    with pytest.raises(ValueError):
        WindGustDetector(WindGustConfig(gust_factor_threshold=1.0))

    det = WindGustDetector()
    with pytest.raises(ValueError):
        det.update(math.nan)
    with pytest.raises(ValueError):
        det.update(-0.5)


def test_detects_sustained_gust_and_latches() -> None:
    cfg = WindGustConfig(
        window_size=4,
        gust_factor_threshold=1.5,
        turbulence_threshold=0.3,
        sustain_count=2,
    )
    det = WindGustDetector(cfg)
    for speed in (4.0, 4.0, 4.0):
        st = det.update(speed)
        assert not st.is_gusting
        assert not st.alert_latched

    st1 = det.update(12.0)
    assert st1.is_gusting
    assert not st1.alert_latched

    st2 = det.update(12.0)
    assert st2.is_gusting
    assert st2.alert_latched

    det.clear_latch()
    st3 = det.update(4.0)
    assert not st3.alert_latched


def _feed(samples: list[float]) -> WindGustStatus:
    det = WindGustDetector()
    status = det.update(samples[0])
    for sample in samples[1:]:
        status = det.update(sample)
    return status


def test_rejects_mean_at_or_below_1e_9() -> None:
    assert _feed([0.0]) == WindGustStatus(0.0, 0.0, 0.0, 1.0, 0.0, False, False)
    with pytest.raises(ValueError, match="mean speed must exceed 1e-9"):
        _feed([0.0, 2e-9])
    assert _feed([0.0, 2.000002e-9]) == WindGustStatus(
        1.000001e-9, 1.000001e-9, 2.000002e-9, 2.0, 1.0, True, False
    )
    assert _feed([0.0, 2e-8]) == WindGustStatus(1e-8, 1e-8, 2e-8, 2.0, 1.0, True, False)


def test_equal_speeds_report_that_mean() -> None:
    cfg = WindGustConfig(window_size=10, sustain_count=100)
    det = WindGustDetector(cfg)
    for _ in range(10):
        st = det.update(0.1)
    assert st.mean_mps == 0.1

    det = WindGustDetector(cfg)
    for _ in range(10):
        st = det.update(3.7)
    assert st.mean_mps == 3.7

    det = WindGustDetector(WindGustConfig(window_size=1, sustain_count=100))
    st = det.update(0.1)
    assert st.mean_mps == 0.1

    det = WindGustDetector(cfg)
    for _ in range(5):
        st = det.update(0.1)
    for _ in range(5):
        st = det.update(0.2)
    assert st.mean_mps == sum([0.1] * 5 + [0.2] * 5) / 10
