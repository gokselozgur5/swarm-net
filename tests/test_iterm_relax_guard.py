"""Unit tests for swarm_net.iterm_relax_guard."""

import math
import pytest

from swarm_net.iterm_relax_guard import ItermRelaxConfig, ItermRelaxGuard


def test_rejects_invalid_config_and_inputs() -> None:
    for bad in (0.0, -1.0, math.nan, math.inf):
        with pytest.raises(ValueError):
            ItermRelaxConfig(cutoff_hz=bad, threshold_dps=40.0)
        with pytest.raises(ValueError):
            ItermRelaxConfig(cutoff_hz=15.0, threshold_dps=bad)
    guard = ItermRelaxGuard(ItermRelaxConfig(cutoff_hz=15.0, threshold_dps=40.0))
    with pytest.raises(ValueError):
        guard.update(math.nan, 1.0, 0.01)
    with pytest.raises(ValueError):
        guard.update(0.0, math.inf, 0.01)
    with pytest.raises(ValueError):
        guard.update(0.0, 1.0, 0.0)


def test_steady_state_passes_error_through() -> None:
    guard = ItermRelaxGuard(ItermRelaxConfig(cutoff_hz=15.0, threshold_dps=40.0))
    assert guard.update(10.0, 5.0, 0.002) == pytest.approx(5.0)
    assert guard.update(10.0, 5.0, 0.002) == pytest.approx(5.0)


def test_rapid_flip_attenuates_and_recovers_after_reset() -> None:
    guard = ItermRelaxGuard(ItermRelaxConfig(cutoff_hz=10.0, threshold_dps=30.0))
    guard.update(0.0, 10.0, 0.001)
    attenuated = guard.update(500.0, 10.0, 0.001)
    assert attenuated == pytest.approx(0.0)
    guard.reset()
    assert guard.update(500.0, 10.0, 0.001) == pytest.approx(10.0)
