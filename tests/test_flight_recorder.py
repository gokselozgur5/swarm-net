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


def test_freeze_on_fault_and_pre_post_window_export() -> None:
    cfg = FlightRecorderConfig(capacity=5, pre_fault_frames=3, post_fault_frames=2, vehicle_id="uav-07")
    rec = FlightRecorder(cfg)
    for idx in range(5):
        rec.record(float(idx), "imu", {"v": idx})

    fault_frame = rec.record(5.0, "esc", {"v": 5}, fault_flag=True, fault_reason="esc_overcurrent")
    assert fault_frame is not None and fault_frame.seq == 5
    assert rec.state == RecorderState.POST_CAPTURE
    assert rec.fault_marker is not None and rec.fault_marker.post_remaining == 2

    rec.record(6.0, "imu", {"v": 6})
    assert rec.state == RecorderState.POST_CAPTURE
    rec.record(7.0, "imu", {"v": 7})
    assert rec.state == RecorderState.FROZEN
    assert rec.record(8.0, "imu", {"v": 8}) is None

    window = rec.export_window()
    assert [f.seq for f in window] == [3, 4, 5, 6, 7]

    with pytest.raises(RuntimeError):
        rec.trigger_fault("duplicate_fault")

    rec.reset()
    assert rec.state == RecorderState.ARMED and rec.count == 0 and rec.dropped_frames == 0


def test_immediate_freeze_when_post_fault_frames_is_zero() -> None:
    rec = FlightRecorder(FlightRecorderConfig(capacity=4, pre_fault_frames=2, post_fault_frames=0))
    for idx in range(4):
        rec.record(float(idx), "nav", {"i": idx})
    marker = rec.trigger_fault("manual_abort", timestamp_s=3.5)
    assert marker.trigger_seq == 3 and rec.state == RecorderState.FROZEN
    assert [f.seq for f in rec.export_window()] == [2, 3]
