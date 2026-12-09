"""Unit tests for LiPo cell imbalance and weakest-cell health guard."""

import math
import pytest

from swarm_net.lipo_cell_imbalance import (
    CellHealthSeverity,
    CellImbalanceConfig,
    analyze_pack,
)


def test_healthy_and_weakest_cell() -> None:
    rep = analyze_pack([3.85, 3.83, 3.84, 3.86], ir_mohm=[4.0, 4.2, 4.1, 4.0])
    assert rep.weakest_cell_idx == 1
    assert rep.severity is CellHealthSeverity.HEALTHY
    assert math.isclose(rep.delta_v, 0.03, rel_tol=1e-9)


def test_warning_and_critical_thresholds() -> None:
    warn = analyze_pack([3.80, 3.86, 3.82])
    assert warn.severity is CellHealthSeverity.WARNING
    crit = analyze_pack([3.70, 3.85, 3.82])
    assert crit.severity is CellHealthSeverity.CRITICAL
    ir_crit = analyze_pack([3.85, 3.85], ir_mohm=[4.0, 6.5])
    assert ir_crit.severity is CellHealthSeverity.CRITICAL


def test_invalid_inputs_rejected() -> None:
    with pytest.raises(ValueError):
        analyze_pack([])
    with pytest.raises(ValueError):
        analyze_pack([3.8, math.nan])
    with pytest.raises(ValueError):
        analyze_pack([3.8, 3.8], ir_mohm=[4.0])
    bad = CellImbalanceConfig(warn_delta_v=0.2, crit_delta_v=0.1)
    with pytest.raises(ValueError):
        analyze_pack([3.8, 3.8], cfg=bad)
