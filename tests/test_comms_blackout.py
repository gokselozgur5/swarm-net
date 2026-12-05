"""Unit tests for RF communications blackout dead-reckoning and rally fallback."""

import math
import pytest

from swarm_net.comms_blackout import (
    BlackoutConfig,
    BlackoutTracker,
    DeadReckoningState,
    HazardZone,
    RallyPoint,
    compute_elapsed_blackout,
    estimate_drift_radius,
    evaluate_blackout,
    is_rally_point_safe,
    propagate_dead_reckoning,
    select_nearest_safe_rally,
    validate_blackout_config,
)
from swarm_net.models import Vec3


def test_validate_blackout_config_rejects_invalid_values() -> None:
    validate_blackout_config(BlackoutConfig())
    for bad in (
        BlackoutConfig(blackout_timeout_s=0.0),
        BlackoutConfig(max_drift_radius_m=-5.0),
        BlackoutConfig(base_drift_mps=-0.1),
        BlackoutConfig(wind_drift_gain=math.nan),
        BlackoutConfig(min_rally_clearance_m=-1.0),
    ):
        with pytest.raises(ValueError):
            validate_blackout_config(bad)


def test_elapsed_blackout_and_drift_radius_growth() -> None:
    assert math.isclose(compute_elapsed_blackout(10.0, 22.5), 12.5)
    with pytest.raises(ValueError):
        compute_elapsed_blackout(15.0, 14.0)
    cfg = BlackoutConfig(base_drift_mps=1.0, wind_drift_gain=0.5, max_drift_radius_m=50.0)
    calm = estimate_drift_radius(10.0, Vec3(0.0, 0.0, 0.0), cfg)
    windy = estimate_drift_radius(10.0, Vec3(4.0, 0.0, 0.0), cfg)
    capped = estimate_drift_radius(100.0, Vec3(4.0, 0.0, 0.0), cfg)
    assert math.isclose(calm, 10.0)
    assert math.isclose(windy, 30.0)
    assert math.isclose(capped, 50.0)
