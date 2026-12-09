"""Unit tests for 1D CA-CFAR adaptive radar target detector."""

import math
import pytest

from swarm_net.ca_cfar_detector import CfarConfig, detect_ca_cfar


def test_detects_single_target_above_noise() -> None:
    sig = [1.0] * 21
    sig[10] = 25.0
    cfg = CfarConfig(guard_cells=2, training_cells=4, pfa=1e-3)
    dets = detect_ca_cfar(sig, cfg)
    assert len(dets) == 1
    assert dets[0].index == 10
    assert dets[0].signal > dets[0].threshold


def test_rejects_invalid_config_and_non_finite_inputs() -> None:
    sig = [1.0] * 10
    with pytest.raises(ValueError):
        detect_ca_cfar(sig, CfarConfig(guard_cells=1, training_cells=0, pfa=1e-3))
    with pytest.raises(ValueError):
        detect_ca_cfar(sig, CfarConfig(guard_cells=1, training_cells=2, pfa=1.0))
    with pytest.raises(ValueError):
        detect_ca_cfar([1.0, math.nan, 1.0], CfarConfig(guard_cells=1, training_cells=2, pfa=1e-3))


def test_handles_short_signal_without_error() -> None:
    cfg = CfarConfig(guard_cells=2, training_cells=4, pfa=1e-3)
    assert detect_ca_cfar([1.0] * 4, cfg) == []
