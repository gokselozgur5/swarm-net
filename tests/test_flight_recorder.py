"""Unit tests for fixed-capacity blackbox flight recorder."""

import pytest

from swarm_net.flight_recorder import (
    FlightDump,
    FlightRecorder,
    FlightRecorderConfig,
    RecorderState,
)


def test_config_validation_rejects_invalid_bounds() -> None:
    with pytest.raises(ValueError):
        FlightRecorderConfig(capacity=0, pre_fault_frames=0)
    with pytest.raises(ValueError):
        FlightRecorderConfig(capacity=4, pre_fault_frames=-1)
    with pytest.raises(ValueError):
        FlightRecorderConfig(capacity=4, pre_fault_frames=3, post_fault_frames=2)
    with pytest.raises(ValueError):
        FlightRecorderConfig(capacity=4, pre_fault_frames=2, vehicle_id="   ")


def test_ring_buffer_overwrite_and_payload_isolation() -> None:
    rec = FlightRecorder(FlightRecorderConfig(capacity=3, pre_fault_frames=2, post_fault_frames=1))
    mutable = {"alt": 10.0}
    first = rec.record(1.0, "ekf", mutable)
    assert first is not None and first.seq == 0
    mutable["alt"] = 999.0

    for idx in range(1, 5):
        rec.record(1.0 + idx, "imu", {"step": idx})

    snap = rec.snapshot()
    assert rec.count == 3 and rec.dropped_frames == 2
    assert [f.seq for f in snap] == [2, 3, 4]
    assert first.payload["alt"] == 10.0

    with pytest.raises(ValueError):
        rec.record(4.5, "imu", {})
    with pytest.raises(ValueError):
        rec.record(float("nan"), "imu", {})
    with pytest.raises(ValueError):
        rec.record(5.5, "  ", {})
