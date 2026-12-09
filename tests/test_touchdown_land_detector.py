"""Unit tests for touchdown_land_detector."""

import math
import pytest

from swarm_net.touchdown_land_detector import (
    LandDetectorConfig,
    LandState,
    TouchdownLandDetector,
)


def test_rejects_invalid_config_and_samples() -> None:
    with pytest.raises(ValueError):
        LandDetectorConfig(max_vz_mps=math.nan)
    with pytest.raises(ValueError):
        LandDetectorConfig(landed_dwell_s=0.0)
    det = TouchdownLandDetector()
    with pytest.raises(ValueError):
        det.update(math.inf, 0.0, 0.1, 0.1)
    with pytest.raises(ValueError):
        det.update(0.0, 0.0, 0.1, 0.0)


def test_transitions_through_all_states_and_resets_on_takeoff() -> None:
    det = TouchdownLandDetector()
    assert det.state == LandState.AIRBORNE
    assert det.update(0.1, 0.1, 0.1, 0.20) == LandState.AIRBORNE
    assert det.update(0.1, 0.1, 0.1, 0.10) == LandState.GROUND_CONTACT
    assert det.update(0.1, 0.1, 0.1, 0.50) == LandState.MAYBE_LANDED
    assert det.update(0.1, 0.1, 0.1, 0.80) == LandState.LANDED
    assert det.update(1.0, 0.1, 0.1, 0.10) == LandState.AIRBORNE
