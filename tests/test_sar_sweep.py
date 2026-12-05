"""Unit tests for adaptive SAR sweep planning with wind drift and POD coverage."""

import math
import pytest

from swarm_net.models import Vec3
from swarm_net.sar_sweep import (
    DetectionModel,
    SweepMode,
    SweepSpec,
    WindDrift,
    advance_datum,
    compute_pod,
    cumulative_pod,
    plan_adaptive_expanding_square,
    plan_parallel_track,
    plan_sar_sweep,
    replan_remaining_sweep,
    required_track_spacing,
    resolve_track_spacing,
    select_sweep_mode,
    solve_wind_triangle,
)


def test_spec_and_drift_validation() -> None:
    with pytest.raises(ValueError):
        SweepSpec(Vec3(0.0, 0.0, 0.0), area_width_m=0.0, area_height_m=50.0, sweep_width_m=20.0, airspeed_mps=15.0)
    with pytest.raises(ValueError):
        SweepSpec(Vec3(0.0, 0.0, 0.0), 100.0, 100.0, 20.0, 15.0, overlap_ratio=0.95)
    with pytest.raises(ValueError):
        SweepSpec(Vec3(0.0, 0.0, 0.0), 100.0, 100.0, 20.0, 15.0, target_pod=1.0)
    with pytest.raises(ValueError):
        WindDrift(datum_elapsed_s=-1.0)


def test_pod_models_and_adaptive_spacing() -> None:
    assert compute_pod(1.0, DetectionModel.DEFINITE) == pytest.approx(1.0)
    assert compute_pod(1.0, DetectionModel.RANDOM) == pytest.approx(1.0 - math.exp(-1.0))
    iamsar_c1 = compute_pod(1.0, DetectionModel.IAMSAR)
    assert 0.78 < iamsar_c1 < 0.80
    for model in DetectionModel:
        spacing = required_track_spacing(40.0, 0.85, model)
        assert compute_pod(40.0 / spacing, model) == pytest.approx(0.85, rel=1e-6)
    assert cumulative_pod([0.5, 0.5]) == pytest.approx(0.75)
    spec = SweepSpec(Vec3(0.0, 0.0, 0.0), 200.0, 200.0, 40.0, 15.0, overlap_ratio=0.2)
    assert resolve_track_spacing(spec) == pytest.approx(32.0)
