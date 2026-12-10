"""Unit tests for Rate-Monotonic Scheduling (RMS) exact RTA analyzer."""

import math
import pytest

from swarm_net.rms_schedulability import RmsTask, analyze_rms


def test_validation_guards():
    with pytest.raises(ValueError):
        analyze_rms([])
    with pytest.raises(ValueError):
        analyze_rms([RmsTask(period=math.nan, wcet=1.0)])
    with pytest.raises(ValueError):
        analyze_rms([RmsTask(period=0.0, wcet=1.0)])
    with pytest.raises(ValueError):
        analyze_rms([RmsTask(period=10.0, wcet=math.inf)])
    with pytest.raises(ValueError):
        analyze_rms([RmsTask(period=10.0, wcet=-1.0)])


def test_rta_passes_above_liu_layland_bound():
    res = analyze_rms([RmsTask(period=10.0, wcet=5.0), RmsTask(period=5.0, wcet=2.0)])
    assert res.utilization == pytest.approx(0.9)
    assert res.liu_layland_pass is False
    assert res.rta_schedulable is True
    assert res.response_times == [2.0, 9.0]


def test_rta_unschedulable_overload():
    res = analyze_rms([RmsTask(period=4.0, wcet=2.0), RmsTask(period=6.0, wcet=4.0)])
    assert res.liu_layland_pass is False
    assert res.rta_schedulable is False
