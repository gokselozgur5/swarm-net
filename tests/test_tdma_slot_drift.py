import math
import pytest

from swarm_net.tdma_slot_drift import TdmaSlotDriftConfig, evaluate_slot_drift


def test_nominal_margin_does_not_collide() -> None:
    cfg = TdmaSlotDriftConfig(
        slot_duration_ms=20.0,
        guard_band_ms=2.0,
        max_drift_ppm=20.0,
        sync_interval_s=10.0,
    )
    rep = evaluate_slot_drift(cfg)
    assert math.isclose(rep.worst_case_drift_ms, 0.4, abs_tol=1e-9)
    assert math.isclose(rep.remaining_margin_ms, 1.6, abs_tol=1e-9)
    assert not rep.collides


def test_excessive_drift_triggers_collision() -> None:
    cfg = TdmaSlotDriftConfig(
        slot_duration_ms=10.0,
        guard_band_ms=1.0,
        max_drift_ppm=50.0,
        sync_interval_s=15.0,
    )
    rep = evaluate_slot_drift(cfg)
    assert rep.remaining_margin_ms < 0.0
    assert rep.collides


@pytest.mark.parametrize("bad_val", [0.0, -1.0, float("nan"), float("inf")])
def test_rejects_invalid_inputs(bad_val: float) -> None:
    cfg = TdmaSlotDriftConfig(
        slot_duration_ms=10.0,
        guard_band_ms=bad_val,
        max_drift_ppm=10.0,
        sync_interval_s=1.0,
    )
    with pytest.raises(ValueError):
        evaluate_slot_drift(cfg)
