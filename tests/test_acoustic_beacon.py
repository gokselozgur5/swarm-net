"""Unit tests for TDOA acoustic emergency beacon localizer."""

import math
import pytest

from swarm_net.acoustic_beacon import (
    DEFAULT_SPEED_OF_SOUND_MPS,
    AcousticObservation,
    BeaconConfig,
    compute_localization_confidence,
    compute_range_differences,
    filter_valid_observations,
    localize_acoustic_beacon,
    speed_of_sound_at_temp,
    validate_beacon_config,
)
from swarm_net.models import Vec3


def _sim_obs(
    beacon: Vec3,
    nodes: list[tuple[str, Vec3, float]],
    c: float = DEFAULT_SPEED_OF_SOUND_MPS,
) -> list[AcousticObservation]:
    return [AcousticObservation(nid, pos, 10.0 + pos.distance_to(beacon) / c, snr_db=snr) for nid, pos, snr in nodes]


def test_config_and_sound_speed_validation() -> None:
    validate_beacon_config(BeaconConfig())
    assert 342.0 < speed_of_sound_at_temp(20.0) < 344.5
    with pytest.raises(ValueError):
        speed_of_sound_at_temp(-300.0)
    for bad in (
        BeaconConfig(speed_of_sound_mps=0.0),
        BeaconConfig(tolerance_m=-1e-3),
        BeaconConfig(damping=-0.1),
        BeaconConfig(max_iterations=0),
        BeaconConfig(residual_scale_m=math.nan),
    ):
        with pytest.raises(ValueError):
            validate_beacon_config(bad)
