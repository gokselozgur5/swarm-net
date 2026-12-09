"""Unit tests for swarm_net.setpoint_feedforward."""

import math
import pytest

from swarm_net.setpoint_feedforward import FeedforwardConfig, SetpointFeedforward


def test_guards_reject_invalid_params_and_inputs() -> None:
    with pytest.raises(ValueError, match="gain"):
        SetpointFeedforward(FeedforwardConfig(gain=-0.1))
    with pytest.raises(ValueError, match="transition"):
        SetpointFeedforward(FeedforwardConfig(gain=0.5, transition=1.2))
    ff = SetpointFeedforward(FeedforwardConfig(gain=0.5))
    with pytest.raises(ValueError, match="setpoint"):
        ff.update(math.nan, 0.01)
    with pytest.raises(ValueError, match="dt_s"):
        ff.update(0.1, 0.0)


def test_derivative_jitter_lpf_and_transition() -> None:
    ff = SetpointFeedforward(FeedforwardConfig(gain=0.5))
    assert ff.update(0.0, 0.01) == 0.0
    assert ff.update(0.1, 0.01) == pytest.approx(5.0)

    jitter = SetpointFeedforward(FeedforwardConfig(gain=0.5, jitter_threshold=0.1))
    jitter.update(0.0, 0.01)
    assert jitter.update(0.05, 0.01) == pytest.approx(1.25)

    trans = SetpointFeedforward(FeedforwardConfig(gain=0.5, transition=0.5))
    trans.update(-0.1, 0.01)
    assert trans.update(0.0, 0.01) == pytest.approx(2.5)

    lpf = SetpointFeedforward(FeedforwardConfig(gain=0.5, smooth_cutoff_hz=20.0))
    lpf.update(0.0, 0.01)
    out = lpf.update(0.1, 0.01)
    assert 0.0 < out < 5.0
    lpf.reset()
    assert lpf.update(0.2, 0.01) == 0.0
