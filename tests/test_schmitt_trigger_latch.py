"""Unit tests for swarm_net.schmitt_trigger_latch."""

import math
import pytest

from swarm_net.schmitt_trigger_latch import (
    SchmittConfig,
    SchmittTriggerLatch,
    TriggerEdge,
)


def test_config_rejects_invalid_inputs() -> None:
    with pytest.raises(ValueError):
        SchmittConfig(math.nan, 1.0, 0.1, 0.1)
    with pytest.raises(ValueError):
        SchmittConfig(1.0, math.inf, 0.1, 0.1)
    with pytest.raises(ValueError):
        SchmittConfig(2.0, 1.0, 0.1, 0.1)
    with pytest.raises(ValueError):
        SchmittConfig(1.0, 1.0, 0.1, 0.1)
    with pytest.raises(ValueError):
        SchmittConfig(0.0, 1.0, -0.1, 0.1)
    with pytest.raises(ValueError):
        SchmittConfig(0.0, 1.0, 0.1, -0.1)


def test_hysteresis_and_dwell_prevent_chatter() -> None:
    cfg = SchmittConfig(10.0, 20.0, rise_dwell_s=0.5, fall_dwell_s=0.3)
    latch = SchmittTriggerLatch(cfg, initial_state=False)
    assert latch.update(21.0, 0.25) == TriggerEdge.NONE
    assert not latch.state
    assert latch.update(15.0, 0.1) == TriggerEdge.NONE
    assert latch.update(20.0, 0.25) == TriggerEdge.NONE
    assert latch.update(20.0, 0.25) == TriggerEdge.RISING
    assert latch.state
    assert latch.update(15.0, 1.0) == TriggerEdge.NONE
    assert latch.update(10.0, 0.15) == TriggerEdge.NONE
    assert latch.update(9.0, 0.2) == TriggerEdge.FALLING
    assert not latch.state


def test_update_rejects_invalid_and_supports_reset() -> None:
    cfg = SchmittConfig(0.0, 1.0, 0.0, 0.0)
    latch = SchmittTriggerLatch(cfg, initial_state=False)
    with pytest.raises(ValueError):
        latch.update(math.nan, 0.1)
    with pytest.raises(ValueError):
        latch.update(0.5, -0.1)
    assert latch.update(1.0, 0.0) == TriggerEdge.RISING
    latch.reset(False)
    assert not latch.state
