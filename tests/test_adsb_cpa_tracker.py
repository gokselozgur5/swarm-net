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


def test_rejects_cpa_relative_speed_squared_at_or_below_floor() -> None:
    own = (0.0, 0.0, 0.0)
    intr_pos = (10.0, 0.0, 0.0)

    res_stopped = evaluate_cpa(own, own, intr_pos, own)
    assert res_stopped.time_to_cpa_s == 0.0
    assert res_stopped.horizontal_miss_m == 10.0
    assert res_stopped.vertical_miss_m == 0.0
    assert res_stopped.severity is TrafficAlertSeverity.RESOLUTION_ADVISORY

    with pytest.raises(ValueError, match="relative speed squared must exceed 1e-12"):
        evaluate_cpa(own, own, intr_pos, (-1e-6, 0.0, 0.0))

    s_above = math.sqrt(1.000001e-12)
    res_above = evaluate_cpa(own, own, intr_pos, (-s_above, 0.0, 0.0))
    assert res_above.time_to_cpa_s == 60.0
    assert res_above.horizontal_miss_m == 9.99993999997
    assert res_above.vertical_miss_m == 0.0
    assert res_above.severity is TrafficAlertSeverity.RESOLUTION_ADVISORY

    res_fast = evaluate_cpa(own, own, intr_pos, (-1e-5, 0.0, 0.0))
    assert res_fast.time_to_cpa_s == 60.0
    assert res_fast.horizontal_miss_m == 9.9994
    assert res_fast.vertical_miss_m == 0.0
    assert res_fast.severity is TrafficAlertSeverity.RESOLUTION_ADVISORY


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
