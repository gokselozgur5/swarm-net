import math
from dataclasses import replace

import pytest

from swarm_net.coulomb_counter_soc import CoulombCounter, CoulombCounterConfig


def test_rejects_invalid_config_and_inputs() -> None:
    with pytest.raises(ValueError):
        CoulombCounter(CoulombCounterConfig(capacity_ah=0.0), 0.5)
    cc = CoulombCounter(CoulombCounterConfig(), 0.8)
    with pytest.raises(ValueError):
        cc.step(math.nan, 1.0)
    with pytest.raises(ValueError):
        cc.step(1.0, 0.0)
    with pytest.raises(ValueError):
        cc.step(0.0, 1.0, ocv_soc=math.inf)


def test_integrates_discharge_and_charge_trapezoidally() -> None:
    cfg = CoulombCounterConfig(capacity_ah=10.0, peukert_exp=1.0, coulombic_eff=0.9)
    cc = CoulombCounter(cfg, 1.0)
    assert cc.step(10.0, 1800.0) == pytest.approx(0.5)
    assert cc.step(-10.0, 3600.0) == pytest.approx(0.5)


def test_blends_ocv_only_at_rest() -> None:
    cfg = CoulombCounterConfig(ocv_blend_alpha=0.5, rest_current_a=0.2)
    cc = CoulombCounter(cfg, 0.4)
    assert cc.step(1.0, 1.0, ocv_soc=0.9) < 0.45
    assert cc.step(0.0, 1.0, ocv_soc=0.9) > 0.6


def test_rest_blend_rejects_non_finite_ocv_blend_alpha() -> None:
    cc = CoulombCounter(CoulombCounterConfig(ocv_blend_alpha=float("nan")), 1.0)
    with pytest.raises(ValueError):
        cc.step(0.0, 1.0, ocv_soc=0.5)
    finite = CoulombCounter(CoulombCounterConfig(), 1.0).step(0.0, 1.0, ocv_soc=0.5)
    assert finite == 0.9249999999999999


def test_rest_blend_rejects_non_finite_rest_current() -> None:
    cc = CoulombCounter(CoulombCounterConfig(rest_current_a=float("nan")), 1.0)
    with pytest.raises(ValueError):
        cc.step(0.0, 1.0, ocv_soc=0.5)
    finite = CoulombCounter(CoulombCounterConfig(), 1.0).step(0.0, 1.0, ocv_soc=0.5)
    assert finite == 0.9249999999999999


def test_rest_blend_rejects_negative_rest_current() -> None:
    locked = CoulombCounter(CoulombCounterConfig(), 1.0).step(0.0, 1.0, 0.5)
    assert locked == 0.9249999999999999
    zero = CoulombCounter(replace(CoulombCounterConfig(), rest_current_a=0.0), 1.0)
    assert zero.step(0.0, 1.0, 0.5) == 0.9249999999999999
    negative = CoulombCounter(replace(CoulombCounterConfig(), rest_current_a=-1.0), 1.0)
    with pytest.raises(ValueError, match="rest_current_a must be non-negative"):
        negative.step(0.0, 1.0, 0.5)


def test_rest_blend_rejects_negative_ocv_blend_alpha() -> None:
    locked = CoulombCounter(CoulombCounterConfig(), 1.0).step(0.0, 1.0, 0.5)
    assert locked == 0.9249999999999999
    zero = CoulombCounter(replace(CoulombCounterConfig(), ocv_blend_alpha=0.0), 1.0)
    assert zero.step(0.0, 1.0, 0.5) == 1.0
    negative = CoulombCounter(replace(CoulombCounterConfig(), ocv_blend_alpha=-1.0), 1.0)
    with pytest.raises(ValueError, match="ocv_blend_alpha must be non-negative"):
        negative.step(0.0, 1.0, 0.5)


def test_rest_blend_rejects_ocv_blend_alpha_above_one() -> None:
    locked = CoulombCounter(CoulombCounterConfig(), 1.0).step(0.0, 1.0, 0.5)
    assert locked == 0.9249999999999999
    one = CoulombCounter(replace(CoulombCounterConfig(), ocv_blend_alpha=1.0), 1.0)
    assert one.step(0.0, 1.0, 0.5) == 0.5
    above = CoulombCounter(replace(CoulombCounterConfig(), ocv_blend_alpha=2.0), 1.0)
    with pytest.raises(ValueError, match="ocv_blend_alpha must be at most 1"):
        above.step(0.0, 1.0, 0.5)


def test_rest_blend_rejects_ocv_soc_above_one() -> None:
    locked = CoulombCounter(CoulombCounterConfig(), 1.0).step(0.0, 1.0, 0.5)
    assert locked == 0.9249999999999999
    one = CoulombCounter(CoulombCounterConfig(), 1.0)
    assert one.step(0.0, 1.0, 1.0) == 1.0
    above = CoulombCounter(CoulombCounterConfig(), 1.0)
    with pytest.raises(ValueError, match="ocv_soc must be at most 1"):
        above.step(0.0, 1.0, 2.0)


def test_rest_blend_rejects_negative_ocv_soc() -> None:
    locked = CoulombCounter(CoulombCounterConfig(), 1.0).step(0.0, 1.0, 0.5)
    assert locked == 0.9249999999999999
    below = CoulombCounter(CoulombCounterConfig(), 1.0)
    with pytest.raises(ValueError, match="ocv_soc must be non-negative"):
        below.step(0.0, 1.0, -1.0)


def test_rejects_initial_soc_above_one() -> None:
    assert CoulombCounter(CoulombCounterConfig(), 1.0).soc == 1.0
    with pytest.raises(ValueError, match="initial_soc must be at most 1"):
        CoulombCounter(CoulombCounterConfig(), 2.0)


def test_rejects_negative_initial_soc() -> None:
    assert CoulombCounter(CoulombCounterConfig(), 0.0).soc == 0.0
    with pytest.raises(ValueError, match="initial_soc must be non-negative"):
        CoulombCounter(CoulombCounterConfig(), -1.0)


def test_equal_ocv_soc_stays_exact() -> None:
    cfg = CoulombCounterConfig(ocv_blend_alpha=0.3, rest_current_a=0.1)
    cc = CoulombCounter(cfg, 0.1)
    for _ in range(10):
        assert cc.step(0.0, 1.0, ocv_soc=0.1) == 0.1
    cc = CoulombCounter(cfg, 0.5)
    for _ in range(10):
        assert cc.step(0.0, 1.0, ocv_soc=0.5) == 0.5
    cc = CoulombCounter(cfg, 0.1)
    assert cc.step(0.0, 1.0, ocv_soc=None) == 0.1
    cc = CoulombCounter(cfg, 0.1)
    assert cc.step(0.0, 1.0, ocv_soc=0.2) == 0.13
