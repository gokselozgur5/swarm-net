"""Unit tests for flight_event_log."""

import math
import pytest

from swarm_net.flight_event_log import EventSeverity, FlightEventLog


def test_rejects_zero_capacity_and_non_finite_timestamp() -> None:
    with pytest.raises(ValueError, match="capacity"):
        FlightEventLog(0)
    log = FlightEventLog(2)
    with pytest.raises(ValueError, match="timestamp_s"):
        log.record(math.nan, EventSeverity.INFO, "nav", "bad")


def test_evicts_oldest_and_filters_by_min_severity() -> None:
    log = FlightEventLog(2)
    assert log.record(1.0, EventSeverity.INFO, "nav", "ok") == 1
    assert log.record(2.0, EventSeverity.WARN, "bat", "low") == 2
    assert log.record(3.0, EventSeverity.CRITICAL, "esc", "fault") == 3
    assert len(log) == 2
    assert log.evicted_count == 1
    errs = log.query_min_severity(EventSeverity.ERROR)
    assert len(errs) == 1
    assert errs[0].seq_id == 3
