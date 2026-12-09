"""Unit tests for 3D terrain slope hazard classifier."""

import math
import pytest

from swarm_net.slope_hazard_detector import (
    GroundSample,
    SlopeHazardConfig,
    classify_slope_hazard,
)


def test_flat_ground_is_safe():
    samples = [
        GroundSample(0.0, 0.0, 0.0),
        GroundSample(1.0, 0.0, 0.0),
        GroundSample(0.0, 1.0, 0.0),
    ]
    res = classify_slope_hazard(samples)
    assert not res.is_hazard
    assert abs(res.tilt_deg) < 1e-9
    assert abs(res.normal[2] - 1.0) < 1e-9


def test_steep_slope_triggers_hazard():
    samples = [
        GroundSample(0.0, 0.0, 0.0),
        GroundSample(1.0, 0.0, 1.0),
        GroundSample(0.0, 1.0, 0.0),
        GroundSample(1.0, 1.0, 1.0),
    ]
    res = classify_slope_hazard(samples, SlopeHazardConfig(max_safe_tilt_deg=15.0))
    assert res.is_hazard
    assert abs(res.tilt_deg - 45.0) < 1e-6


def test_guards_reject_invalid_inputs():
    with pytest.raises(ValueError, match="at least 3"):
        classify_slope_hazard([GroundSample(0.0, 0.0, 0.0), GroundSample(1.0, 0.0, 0.0)])
    with pytest.raises(ValueError, match="finite"):
        classify_slope_hazard([GroundSample(0.0, 0.0, math.nan), GroundSample(1.0, 0.0, 0.0), GroundSample(0.0, 1.0, 0.0)])
    with pytest.raises(ValueError, match="degenerate"):
        classify_slope_hazard([GroundSample(0.0, 0.0, 0.0), GroundSample(1.0, 1.0, 0.0), GroundSample(2.0, 2.0, 0.0)])
