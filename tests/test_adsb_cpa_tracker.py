import math
import pytest

from swarm_net.adsb_cpa_tracker import (
    CpaConfig,
    TrafficAlertSeverity,
    evaluate_cpa,
)


def test_head_on_resolution_advisory() -> None:
    res = evaluate_cpa(
        (0.0, 0.0, 100.0),
        (20.0, 0.0, 0.0),
        (1000.0, 0.0, 100.0),
        (-20.0, 0.0, 0.0),
    )
    assert math.isclose(res.time_to_cpa_s, 25.0, abs_tol=1e-6)
    assert res.horizontal_miss_m < 1e-6
    assert res.vertical_miss_m < 1e-6
    assert res.severity is TrafficAlertSeverity.RESOLUTION_ADVISORY


def test_traffic_advisory_band() -> None:
    res = evaluate_cpa(
        (0.0, 0.0, 100.0),
        (20.0, 0.0, 0.0),
        (1000.0, 1000.0, 300.0),
        (-20.0, 0.0, 0.0),
    )
    assert res.severity is TrafficAlertSeverity.TRAFFIC_ADVISORY


def test_diverging_traffic_is_clear() -> None:
    res = evaluate_cpa(
        (0.0, 0.0, 100.0),
        (-20.0, 0.0, 0.0),
        (2000.0, 0.0, 500.0),
        (20.0, 0.0, 0.0),
    )
    assert res.time_to_cpa_s == 0.0
    assert res.severity is TrafficAlertSeverity.CLEAR


def test_rejects_non_finite_and_non_positive() -> None:
    with pytest.raises(ValueError):
        evaluate_cpa((math.nan, 0.0, 0.0), (0.0, 0.0, 0.0), (1.0, 1.0, 1.0), (0.0, 0.0, 0.0))
    with pytest.raises(ValueError):
        evaluate_cpa(
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 0.0),
            (1.0, 1.0, 1.0),
            (0.0, 0.0, 0.0),
            CpaConfig(ra_horizontal_m=0.0),
        )
