"""Parity tests for the capped speed that closes the remaining distance."""

import pytest

from swarm_net.patrol_pace import PaceInput, patrol_pace


def test_the_cap_binds_when_the_step_is_short():
    assert patrol_pace(PaceInput(10.0, 2.0, 4.0)) == pytest.approx(4.0, abs=1e-12)


def test_an_open_cap_uses_remaining_over_dt():
    assert patrol_pace(PaceInput(10.0, 4.0, 5.0)) == pytest.approx(2.5, abs=1e-12)


def test_nothing_remaining_is_zero_speed():
    assert patrol_pace(PaceInput(0.0, 1.0, 5.0)) == pytest.approx(0.0, abs=1e-12)


def test_a_zero_cap_is_rejected():
    with pytest.raises(ValueError, match="max_speed_mps must be finite and > 0"):
        patrol_pace(PaceInput(10.0, 1.0, 0.0))
