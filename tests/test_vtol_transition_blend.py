import math
import pytest

from swarm_net.vtol_transition_blend import (
    VtolMode,
    VtolTransitionBlender,
    VtolTransitionConfig,
)


def _cfg() -> VtolTransitionConfig:
    return VtolTransitionConfig(v_blend_start_mps=12.0, v_blend_end_mps=22.0, hysteresis_mps=1.0, timeout_s=5.0)


def test_rejects_invalid_and_non_finite_config() -> None:
    with pytest.raises(ValueError):
        VtolTransitionConfig(v_blend_start_mps=12.0, v_blend_end_mps=12.0, hysteresis_mps=1.0, timeout_s=5.0)
    with pytest.raises(ValueError):
        VtolTransitionConfig(v_blend_start_mps=12.0, v_blend_end_mps=math.nan, hysteresis_mps=1.0, timeout_s=5.0)


def test_transitions_with_hysteresis_and_computes_weights() -> None:
    b = VtolTransitionBlender(_cfg())
    assert b.step(12.5, 0.5).mode is VtolMode.MULTIROTOR
    mid = b.step(17.0, 0.5)
    assert mid.mode is VtolMode.TRANSITIONING
    assert mid.fw_weight == pytest.approx(0.5)
    assert mid.mc_weight == pytest.approx(0.5)
    assert b.step(22.0, 0.5).mode is VtolMode.FIXED_WING
    assert b.step(21.5, 0.5).mode is VtolMode.FIXED_WING
    assert b.step(21.0, 0.5).mode is VtolMode.TRANSITIONING


def test_aborts_on_timeout_and_resets() -> None:
    b = VtolTransitionBlender(_cfg())
    assert b.step(14.0, 3.0).mode is VtolMode.TRANSITIONING
    ab = b.step(14.0, 2.5)
    assert ab.mode is VtolMode.ABORTED
    assert ab.mc_weight == 1.0
    b.reset()
    assert b.mode is VtolMode.MULTIROTOR
