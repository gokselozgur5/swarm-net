import math
import pytest

from swarm_net.alpha_beta_tracker import AlphaBetaTracker


def test_rejects_invalid_params_and_dt():
    with pytest.raises(ValueError):
        AlphaBetaTracker(alpha=0.0, beta=0.1)
    with pytest.raises(ValueError):
        AlphaBetaTracker(alpha=1.1, beta=0.1)
    with pytest.raises(ValueError):
        AlphaBetaTracker(alpha=math.nan, beta=0.1)
    with pytest.raises(ValueError):
        AlphaBetaTracker.benedict_bordner(math.inf)

    tracker = AlphaBetaTracker.benedict_bordner(0.5)
    with pytest.raises(ValueError):
        tracker.update(1.0, 0.0)
    with pytest.raises(ValueError):
        tracker.update(math.nan, 0.1)
    with pytest.raises(ValueError):
        tracker.predict(-0.1)
    with pytest.raises(ValueError):
        tracker.lookahead(3, 0.0)


def test_tracks_constant_velocity_and_lookahead():
    tracker = AlphaBetaTracker.benedict_bordner(0.4)
    dt = 0.5
    vel = 4.0
    for step in range(40):
        tracker.update(vel * step * dt, dt)

    assert abs(tracker.state.velocity - vel) < 0.05
    future = tracker.lookahead(4, dt)
    assert abs(future.position - (tracker.state.position + vel * 2.0)) < 0.1
