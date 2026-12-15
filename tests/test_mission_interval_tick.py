"""Unit tests for mission_interval_tick."""

import math
import pytest

from swarm_net.mission_interval_tick import MissionIntervalTick


def test_rejects_invalid_config_and_backward_clock() -> None:
    with pytest.raises(ValueError):
        MissionIntervalTick(0.0)
    with pytest.raises(ValueError):
        MissionIntervalTick(math.nan)
    with pytest.raises(ValueError):
        MissionIntervalTick(1.0, math.inf)

    sched = MissionIntervalTick(1.0, 0.0)
    with pytest.raises(ValueError):
        sched.step(math.inf)
    sched.step(2.0)
    with pytest.raises(ValueError):
        sched.step(1.5)


def test_tracks_phase_jitter_missed_ticks_and_next_deadline() -> None:
    sched = MissionIntervalTick(period_sec=0.5, phase_offset_sec=1.0)
    pre = sched.step(0.4)
    assert not pre.fired
    assert pre.next_deadline_sec == 1.0

    t0 = sched.step(1.05)
    assert t0.fired and t0.tick_index == 0 and t0.missed_ticks == 0
    assert t0.phase_jitter_sec == pytest.approx(0.05)

    same = sched.step(1.25)
    assert not same.fired and same.tick_index == 0

    jump = sched.step(2.6)
    assert jump.fired and jump.tick_index == 3 and jump.missed_ticks == 2
    assert jump.next_deadline_sec == pytest.approx(3.0)


def test_step_counts_tick_when_ratio_is_an_ulp_under_an_integer() -> None:
    o = MissionIntervalTick(0.1).step(0.3)
    assert o.tick_index == 3
    assert o.fired is True
    assert o.missed_ticks == 3
    assert o.next_deadline_sec == 0.4

    o = MissionIntervalTick(0.1).step(0.1 + 0.1 + 0.1)
    assert o.tick_index == 3
    assert o.missed_ticks == 3
    assert o.next_deadline_sec == 0.4
    assert o.phase_jitter_sec == 0.0

    o = MissionIntervalTick(0.1).step(0.1)
    assert o.tick_index == 1
    assert o.next_deadline_sec == 0.2

    o = MissionIntervalTick(0.1).step(0.2)
    assert o.tick_index == 2
    assert o.next_deadline_sec == 0.30000000000000004

    o = MissionIntervalTick(0.1).step(0.25)
    assert o.tick_index == 2
    assert o.next_deadline_sec == 0.30000000000000004
