"""Unit tests for the Python triplex sensor voter."""

import math
import pytest

from swarm_net.triplex_sensor_voter import ChannelStatus, TriplexVoter, VoteResult, VoterConfig


def test_nominal_median_and_nan_rejection() -> None:
    voter = TriplexVoter()
    res = voter.vote([10.0, 10.4, 9.8])
    assert res.value == pytest.approx(10.0)
    assert res.active_channels == 3
    res2 = voter.vote([math.nan, 10.2, 10.6])
    assert res2.value == pytest.approx(10.4)
    assert res2.statuses[0] == ChannelStatus.SUSPECT


def test_fault_isolation_and_recovery() -> None:
    voter = TriplexVoter(VoterConfig(max_deviation=1.0, fault_threshold=2, recovery_threshold=2))
    voter.vote([10.0, 10.1, 50.0])
    iso = voter.vote([10.0, 10.2, 50.0])
    assert iso.statuses[2] == ChannelStatus.ISOLATED
    voter.vote([10.0, 10.1, 10.0])
    rec = voter.vote([10.0, 10.1, 10.0])
    assert rec.statuses[2] == ChannelStatus.HEALTHY


def test_nan_recovery_threshold_rejected() -> None:
    voter = TriplexVoter(VoterConfig(fault_threshold=1, recovery_threshold=1))
    first = voter.vote((0.0, 0.0, 100.0))
    assert first == VoteResult(
        value=0.0,
        active_channels=3,
        statuses=(ChannelStatus.HEALTHY, ChannelStatus.HEALTHY, ChannelStatus.ISOLATED),
    )
    second = voter.vote((0.0, 0.0, 0.0))
    assert second == VoteResult(
        value=0.0,
        active_channels=2,
        statuses=(ChannelStatus.HEALTHY, ChannelStatus.HEALTHY, ChannelStatus.HEALTHY),
    )
    with pytest.raises(ValueError, match="Invalid voter configuration"):
        TriplexVoter(VoterConfig(fault_threshold=1, recovery_threshold=float("nan")))
    with pytest.raises(ValueError, match="Invalid voter configuration"):
        TriplexVoter(VoterConfig(fault_threshold=float("nan"), recovery_threshold=1))


def test_invalid_config_and_all_nan_error() -> None:
    with pytest.raises(ValueError):
        TriplexVoter(VoterConfig(max_deviation=0.0))
    voter = TriplexVoter()
    with pytest.raises(ValueError):
        voter.vote([math.nan, math.inf, -math.inf])
