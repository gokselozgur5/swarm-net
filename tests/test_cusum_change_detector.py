"""Unit tests for swarm_net.cusum_change_detector."""

import math
import pytest

from swarm_net.cusum_change_detector import CusumDetector, DriftDirection


def test_rejects_invalid_config() -> None:
    with pytest.raises(ValueError):
        CusumDetector(math.nan, 0.5, 3.0)
    with pytest.raises(ValueError):
        CusumDetector(10.0, -0.1, 3.0)
    with pytest.raises(ValueError):
        CusumDetector(10.0, 0.5, 0.0)


def test_detects_positive_and_negative_drift_and_resets() -> None:
    det = CusumDetector(target_mean=10.0, slack=0.5, threshold=3.0)
    assert det.update(10.3) is DriftDirection.NONE
    assert det.update(12.0) is DriftDirection.NONE
    assert det.update(12.5) is DriftDirection.POSITIVE
    assert det.upper > 3.0

    det.reset()
    assert det.samples == 0
    assert det.upper == 0.0
    assert det.lower == 0.0

    assert det.update(8.0) is DriftDirection.NONE
    assert det.update(7.5) is DriftDirection.NEGATIVE
    with pytest.raises(ValueError):
        det.update(math.inf)
    assert det.samples == 2
