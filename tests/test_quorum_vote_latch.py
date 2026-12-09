import math
import pytest

from swarm_net.quorum_vote_latch import QuorumVoteLatch


def test_rejects_invalid_config_and_votes():
    with pytest.raises(ValueError):
        QuorumVoteLatch(math.nan, 10.0, 5.0)
    with pytest.raises(ValueError):
        QuorumVoteLatch(0.5, 10.0, 5.0)
    with pytest.raises(ValueError):
        QuorumVoteLatch(0.67, 0.0, 5.0)
    with pytest.raises(ValueError):
        QuorumVoteLatch(0.67, 10.0, math.inf)

    q = QuorumVoteLatch(0.67, 10.0, 5.0)
    with pytest.raises(ValueError):
        q.cast_vote("", True, 1.0, 1.0)
    with pytest.raises(ValueError):
        q.cast_vote("n1", True, 0.0, 1.0)
    with pytest.raises(ValueError):
        q.cast_vote("n1", True, 1.0, -1.0)


def test_deduplicates_prunes_and_latches():
    q = QuorumVoteLatch(0.67, 10.0, 5.0)
    s1 = q.cast_vote("n1", True, 4.0, 1.0)
    assert s1.yes_weight == 4.0
    s2 = q.cast_vote("n1", False, 4.0, 2.0)
    assert (s2.yes_weight, s2.no_weight, s2.active_voters) == (0.0, 4.0, 1)
    s3 = q.cast_vote("n2", True, 4.0, 8.0)
    assert (s3.yes_weight, s3.no_weight, s3.latched) == (4.0, 0.0, None)
    s4 = q.cast_vote("n3", True, 3.0, 9.0)
    assert s4.latched is True
    s5 = q.cast_vote("n4", False, 10.0, 10.0)
    assert s5.latched is True
