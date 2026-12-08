"""Unit tests for fixed-capacity blackbox flight recorder."""

import copy
import math

import pytest

from swarm_net.flight_recorder import (
    FlightDump,
    FlightFrame,
    FlightRecorder,
    FlightRecorderConfig,
    RecorderState,
)


@pytest.mark.parametrize(
    ("field_name", "bad"),
    [
        ("capacity", 2.5),
        ("capacity", True),
        ("pre_fault_frames", 1.5),
        ("pre_fault_frames", False),
        ("post_fault_frames", 0.5),
        ("post_fault_frames", True),
    ],
)
def test_config_rejects_fractional_and_boolean_counts(field_name: str, bad: object) -> None:
    kwargs: dict[str, object] = {"capacity": 4, "pre_fault_frames": 1, "post_fault_frames": 0}
    kwargs[field_name] = bad
    with pytest.raises(ValueError, match=field_name):
        FlightRecorderConfig(**kwargs)


@pytest.mark.parametrize(
    ("capacity", "pre", "post"),
    [(1, 0, 0), (4, 4, 0), (4, 0, 4), (8, 3, 5)],
)
def test_config_accepts_integer_count_boundaries(capacity: int, pre: int, post: int) -> None:
    cfg = FlightRecorderConfig(capacity=capacity, pre_fault_frames=pre, post_fault_frames=post)
    assert (cfg.capacity, cfg.pre_fault_frames, cfg.post_fault_frames) == (capacity, pre, post)


def test_config_stores_integral_floats_as_counts() -> None:
    cfg = FlightRecorderConfig(capacity=4.0, pre_fault_frames=2.0, post_fault_frames=0.0)
    assert (type(cfg.capacity), type(cfg.pre_fault_frames), type(cfg.post_fault_frames)) == (int, int, int)
    assert (cfg.capacity, cfg.pre_fault_frames, cfg.post_fault_frames) == (4, 2, 0)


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
    frozen = rec.export_window()
    marker = rec.fault_marker
    dropped = rec.dropped_frames
    assert rec.record(0.0, "imu", {"late": True}) is None
    assert rec.record(8.0, "imu", {"v": 8}) is None
    assert rec.fault_marker == marker and rec.dropped_frames == dropped
    assert rec.export_window() == frozen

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


def test_checksummed_dump_round_trip_and_tamper_detection() -> None:
    rec = FlightRecorder(FlightRecorderConfig(capacity=6, pre_fault_frames=2, post_fault_frames=1, vehicle_id="drone-9"))
    for idx in range(4):
        rec.record(float(idx), "ekf", {"alt": idx * 1.5})
    rec.record(4.0, "fault", {"code": "EKF_DIV"}, fault_flag=True, fault_reason="ekf_divergence")
    rec.record(5.0, "ekf", {"alt": 0.0})

    dump = rec.dump()
    assert dump.verify_checksum()
    assert dump.vehicle_id == "drone-9" and dump.fault_reason == "ekf_divergence"
    assert [f.seq for f in dump.frames] == [3, 4, 5]

    full_dump = rec.dump(window_only=False)
    assert full_dump.verify_checksum() and len(full_dump.frames) == 6

    raw = rec.dump_json()
    restored = FlightDump.from_json(raw)
    assert restored == dump

    tampered_raw = raw.replace("ekf_divergence", "benign_notice")
    with pytest.raises(ValueError, match="checksum mismatch"):
        FlightDump.from_json(tampered_raw)
    assert not FlightDump.from_json(tampered_raw, verify=False).verify_checksum()


def test_fault_trigger_before_any_frame_captures_post_window() -> None:
    rec = FlightRecorder(FlightRecorderConfig(capacity=4, pre_fault_frames=2, post_fault_frames=2))
    marker = rec.trigger_fault("preflight_sensor_fault")
    assert marker.trigger_seq is None and rec.state == RecorderState.POST_CAPTURE
    rec.record(1.0, "imu", {"ok": False})
    rec.record(2.0, "imu", {"ok": False})
    assert rec.state == RecorderState.FROZEN
    assert [f.seq for f in rec.export_window()] == [0, 1]


def test_rejects_nested_non_finite_payload_without_mutating_recorder() -> None:
    rec = FlightRecorder(FlightRecorderConfig(capacity=5, pre_fault_frames=2, post_fault_frames=0))
    rec.record(1.0, "imu", {"alt": 10.0})
    prior_count = rec.count
    prior_state = rec.state
    prior_dump = rec.dump()
    assert prior_dump.verify_checksum()

    with pytest.raises(ValueError, match="strict JSON"):
        rec.record(
            2.0,
            "esc",
            {"reading": {"mag": float("nan")}},
            fault_flag=True,
            fault_reason="sensor_fault",
        )

    assert rec.count == prior_count and rec.state == prior_state and rec.fault_marker is None
    assert rec.dump() == prior_dump
    rec.dump_json()


def test_none_missing_reading_archives_with_verified_checksum() -> None:
    rec = FlightRecorder(
        FlightRecorderConfig(capacity=4, pre_fault_frames=2, post_fault_frames=0, vehicle_id="uav-1"),
    )
    rec.record(1.0, "imu", {"alt": 10.0})
    rec.record(2.0, "baro", {"pressure_pa": None}, fault_flag=True, fault_reason="baro_dropout")
    raw = rec.dump_json()
    restored = FlightDump.from_json(raw, verify=True)
    assert restored.frames[-1].payload["pressure_pa"] is None


def test_valid_fault_after_strict_json_rejection_freezes_and_exports() -> None:
    rec = FlightRecorder(FlightRecorderConfig(capacity=5, pre_fault_frames=2, post_fault_frames=1))
    rec.record(1.0, "imu", {"v": 1})
    with pytest.raises(ValueError, match="strict JSON"):
        rec.record(2.0, "esc", {"x": math.inf}, fault_flag=True, fault_reason="ignored")
    fault_frame = rec.record(3.0, "esc", {"code": "trip"}, fault_flag=True, fault_reason="esc_trip")
    assert fault_frame is not None and fault_frame.seq == 1
    rec.record(4.0, "imu", {"v": 4})
    assert rec.state == RecorderState.FROZEN
    FlightDump.from_json(rec.dump_json(), verify=True)


def _one_frame_recorder() -> FlightRecorder:
    return FlightRecorder(FlightRecorderConfig(capacity=1, pre_fault_frames=1, post_fault_frames=0))


def test_legacy_positional_dump_checksum_round_trips() -> None:
    original = _one_frame_recorder().dump()
    positional = FlightDump(
        original.vehicle_id, original.state, original.capacity, original.dropped_frames,
        original.trigger_seq, original.fault_reason, original.frames, original.checksum_sha256,
    )
    assert positional.verify_checksum()
    assert positional.trigger_timestamp_s is None
    assert FlightDump.from_json(positional.to_json()) == original


def test_nested_string_keys_round_trip_with_float_timestamp() -> None:
    rec = _one_frame_recorder()
    payload = {"reading": {"2": 0.2, "10": 1.0}}
    rec.record(1.0, "baro", payload, fault_flag=True, fault_reason="flag")
    restored = FlightDump.from_json(rec.dump_json(), verify=True)
    frame = restored.frames[0]
    assert frame.timestamp_s == 1.0 and frame.payload["reading"] == payload["reading"]


def test_integer_and_ambiguous_keys_leave_recorder_matching_control() -> None:
    control = _one_frame_recorder()
    rec = _one_frame_recorder()
    with pytest.raises(ValueError, match="mapping keys"):
        rec.record(1.0, "baro", {"reading": {2: "a", 10: "b"}}, fault_flag=True, fault_reason="flag")
    assert rec.count == control.count and rec.state == control.state and rec.dump() == control.dump()
    with pytest.raises(ValueError, match="ambiguous"):
        rec.record(1.0, "baro", {"reading": {2: "a", "2": "b"}}, fault_flag=True, fault_reason="flag")
    good = {"reading": {"2": 0.2, "10": 1.0}}
    rec.record(1.0, "baro", good, fault_flag=True, fault_reason="flag")
    control.record(1.0, "baro", good, fault_flag=True, fault_reason="flag")
    assert rec.count == control.count and rec.state == control.state and rec.dump() == control.dump()
    FlightDump.from_json(rec.dump_json(), verify=True)


_LEGACY_INTEGER_TIMESTAMP_DUMP = (
    '{"capacity":1,"checksum_sha256":"b92868fe7fa9c77302992b8e405e03314f0a7bb4cf4a0260256afd4ead9f3553",'
    '"dropped_frames":0,"fault_reason":"flag","frames":[{"channel":"baro","fault_flag":true,'
    '"payload":{"alt":1},"seq":0,"timestamp_s":1}],"state":"frozen","trigger_seq":0,"vehicle_id":"uav-1"}'
)


def test_integer_timestamp_json_round_trip_and_legacy_dump() -> None:
    cfg = FlightRecorderConfig(capacity=1, pre_fault_frames=1, post_fault_frames=0, vehicle_id="uav-1")
    for timestamp in (1, 1.0, 1.5):
        rec = FlightRecorder(cfg)
        rec.record(timestamp, "baro", {"alt": 1}, fault_flag=True, fault_reason="flag")
        restored = FlightDump.from_json(rec.dump_json())
        assert restored.frames[0].timestamp_s == float(timestamp)
        again = FlightDump.from_json(restored.to_json())
        assert again.verify_checksum() and again.frames[0].timestamp_s == float(timestamp)

    legacy = FlightDump.from_json(_LEGACY_INTEGER_TIMESTAMP_DUMP)
    assert legacy.verify_checksum() and legacy.frames[0].timestamp_s == 1.0
    reexported = FlightDump.from_json(legacy.to_json())
    assert reexported.verify_checksum() and reexported.frames[0].timestamp_s == 1.0
    tampered = _LEGACY_INTEGER_TIMESTAMP_DUMP.replace('"alt":1', '"alt":2', 1)
    with pytest.raises(ValueError, match="checksum mismatch"):
        FlightDump.from_json(tampered)


def test_rejected_fault_reason_leaves_ring_and_sequence() -> None:
    empty = FlightRecorder(FlightRecorderConfig(capacity=2, pre_fault_frames=1, post_fault_frames=0))
    with pytest.raises(ValueError, match="reason must be non-empty"):
        empty.record(1.0, "imu", {"ok": True}, fault_flag=True, fault_reason="   ")
    assert empty.count == 0 and empty.dropped_frames == 0
    assert empty.state == RecorderState.ARMED and empty.fault_marker is None
    retry = empty.record(1.0, "imu", {"ok": True}, fault_flag=True, fault_reason="sensor")
    assert retry is not None and retry.seq == 0

    full = FlightRecorder(FlightRecorderConfig(capacity=1, pre_fault_frames=1, post_fault_frames=0))
    kept = full.record(1.0, "imu", {"v": 1})
    assert kept is not None and full.dropped_frames == 0
    with pytest.raises(ValueError, match="reason must be non-empty"):
        full.record(2.0, "imu", {"v": 2}, fault_flag=True, fault_reason="  ")
    assert full.count == 1 and full.dropped_frames == 0 and full.snapshot()[0].seq == kept.seq
    with pytest.raises(ValueError, match="monotonic"):
        full.record(0.5, "imu", {"v": 2})
    again = full.record(2.0, "imu", {"v": 2}, fault_flag=True, fault_reason="real")
    assert again is not None and again.seq == 1

    plain = FlightRecorder(FlightRecorderConfig(capacity=2, pre_fault_frames=1, post_fault_frames=0))
    flagged = plain.record(1.0, "imu", {"ok": True}, fault_flag=True)
    assert flagged is not None and plain.fault_marker is not None
    assert plain.fault_marker.reason == "frame_fault"


def test_manual_trigger_timestamp_survives_verified_export() -> None:
    """Distinct manual marks stay distinct; a missing archive field stays unknown."""
    cfg = FlightRecorderConfig(capacity=4, pre_fault_frames=2, post_fault_frames=0)
    recovered: list[float | None] = []
    for mark in (2.5, 3.5):
        rec = FlightRecorder(cfg)
        rec.record(1.0, "nav", {"i": 1})
        rec.record(2.0, "nav", {"i": 2})
        rec.trigger_fault("manual", timestamp_s=mark)
        restored = FlightDump.from_json(rec.dump_json())
        assert restored.verify_checksum()
        recovered.append(restored.trigger_timestamp_s)
    assert recovered == [2.5, 3.5]

    early = FlightRecorder(cfg)
    early.trigger_fault("preflight", timestamp_s=0.25)
    opened = FlightDump.from_json(early.dump_json())
    assert opened.trigger_seq is None and opened.trigger_timestamp_s == 0.25
    assert opened.verify_checksum()

    legacy = FlightDump.from_json(_LEGACY_INTEGER_TIMESTAMP_DUMP)
    assert legacy.verify_checksum() and legacy.trigger_timestamp_s is None

    idle = FlightRecorder(cfg)
    idle.record(1.0, "nav", {"i": 1})
    assert idle.dump().trigger_timestamp_s is None
    assert "trigger_timestamp_s" not in idle.dump_json()


def test_pre_incident_frame_does_not_fill_post_fault_window() -> None:
    """A timestamp equal to the marker is the incident, not an earlier frame."""
    rec = FlightRecorder(FlightRecorderConfig(capacity=4, pre_fault_frames=1, post_fault_frames=1))
    rec.trigger_fault("manual", timestamp_s=10)
    with pytest.raises(ValueError, match="chronology"):
        rec.record(9, "imu", {"v": 9})
    assert rec.count == 0 and rec.state == RecorderState.POST_CAPTURE
    assert rec.fault_marker is not None and rec.fault_marker.post_remaining == 1
    later = rec.record(11, "imu", {"v": 11})
    assert later is not None and rec.state == RecorderState.FROZEN
    assert [frame.timestamp_s for frame in rec.export_window()] == [11.0]


def test_backdated_manual_marker_is_rejected() -> None:
    rec = FlightRecorder(FlightRecorderConfig(capacity=4, pre_fault_frames=1, post_fault_frames=1))
    rec.record(10, "nav", {"v": 10})
    with pytest.raises(ValueError, match="chronology"):
        rec.trigger_fault("manual", timestamp_s=9)
    assert rec.state == RecorderState.ARMED and rec.fault_marker is None
    marker = rec.trigger_fault("manual", timestamp_s=10)
    assert marker.trigger_timestamp_s == 10.0 and rec.state == RecorderState.POST_CAPTURE


@pytest.mark.parametrize("capacity, full_excludes_marker", [(3, True), (4, False)])
def test_dump_reports_whether_the_trigger_record_is_retained(capacity, full_excludes_marker):
    rec = FlightRecorder(FlightRecorderConfig(capacity, pre_fault_frames=0, post_fault_frames=3))
    rec.record(0.0, "archive", {}, fault_flag=True)
    for timestamp in (1.0, 2.0, 3.0):
        rec.record(timestamp, "archive", {})
    for window_only, expected in ((True, True), (False, full_excludes_marker)):
        restored = FlightDump.from_json(rec.dump_json(window_only=window_only))
        assert restored.trigger_seq == 0
        assert restored.trigger_timestamp_s == 0.0
        assert restored.marked_frame_excluded is expected
        assert (0 not in [frame.seq for frame in restored.frames]) is expected


def test_zero_pre_fault_budget_names_excluded_marked_frame() -> None:
    """A zero pre-fault window may omit the trigger, but the dump must say so."""
    rec = FlightRecorder(FlightRecorderConfig(capacity=4, pre_fault_frames=0, post_fault_frames=1))
    rec.record(1.0, "fault", {"code": "esc"}, fault_flag=True, fault_reason="esc_overcurrent")
    rec.record(2.0, "note", {"text": "later"})
    window = rec.dump()
    full = rec.dump(window_only=False)
    assert window.trigger_seq == 0 and [frame.seq for frame in window.frames] == [1]
    assert [frame.seq for frame in full.frames] == [0, 1]
    assert window.marked_frame_excluded is True
    restored = FlightDump.from_json(window.to_json())
    assert restored.marked_frame_excluded is True and restored.verify_checksum()
    idle = FlightRecorder(FlightRecorderConfig(capacity=4, pre_fault_frames=0, post_fault_frames=1))
    idle.record(1.0, "nav", {"i": 1})
    assert idle.dump().trigger_seq is None and idle.dump().marked_frame_excluded is False
    kept = FlightRecorder(FlightRecorderConfig(capacity=4, pre_fault_frames=1, post_fault_frames=0))
    kept.record(1.0, "fault", {"code": "esc"}, fault_flag=True, fault_reason="esc")
    assert kept.dump().frames[0].seq == 0 and kept.dump().marked_frame_excluded is False


_FULL_INCIDENT_DUMP = (
    '{"capacity":4,"checksum_sha256":"5e3b3b2d8bb4944bc5c4808ed9ed113f55a5010d060631a8ea787088e59ab1d2",'
    '"dropped_frames":0,"fault_reason":"esc_trip","frames":[{"channel":"imu","fault_flag":false,'
    '"payload":{"reading":{"10":1.0,"2":0.2}},"seq":0,"timestamp_s":1.25},{"channel":"esc",'
    '"fault_flag":true,"payload":{"code":"trip"},"seq":1,"timestamp_s":2.5},{"channel":"imu",'
    '"fault_flag":false,"payload":{"reading":{"2":0.4}},"seq":2,"timestamp_s":3.75}],"state":"frozen",'
    '"trigger_seq":1,"trigger_timestamp_s":2.5,"vehicle_id":"uav-1"}'
)


def _incident_recorder() -> FlightRecorder:
    rec = FlightRecorder(
        FlightRecorderConfig(capacity=4, pre_fault_frames=1, post_fault_frames=1, vehicle_id="uav-1"),
    )
    rec.record(1.25, "imu", {"reading": {"2": 0.2, "10": 1.0}})
    rec.record(2.5, "esc", {"code": "trip"}, fault_flag=True, fault_reason="esc_trip")
    rec.record(3.75, "imu", {"reading": {"2": 0.4}})
    return rec


def test_dump_json_materializes_each_selected_frame_once(monkeypatch: pytest.MonkeyPatch) -> None:
    rec = _incident_recorder()
    calls = 0
    original = FlightFrame.to_dict

    def counting(self: FlightFrame) -> dict[str, object]:
        nonlocal calls
        calls += 1
        return original(self)

    monkeypatch.setattr(FlightFrame, "to_dict", counting)
    full = rec.dump_json(window_only=False)
    assert calls == 3 and full == _FULL_INCIDENT_DUMP
    assert FlightDump.from_json(full).verify_checksum()
    calls = 0
    window = rec.dump_json()
    assert calls == 2
    FlightDump.from_json(window, verify=True)
    exported = rec.dump(window_only=False)
    exported.frames[0].payload["reading"]["2"] = 99.0
    assert rec.snapshot()[0].payload["reading"]["2"] == 0.2
    assert rec.dump_json(window_only=False) == _FULL_INCIDENT_DUMP


def test_one_frame_export_detaches_only_the_returned_frame(monkeypatch: pytest.MonkeyPatch) -> None:
    class CountedSlots(list):
        visits = 0

        def __getitem__(self, key):
            self.visits += 1
            return super().__getitem__(key)

    original = copy.deepcopy
    frame_copies = 0

    def counting(obj: object, memo: dict[int, object] | None = None) -> object:
        nonlocal frame_copies
        if isinstance(obj, FlightFrame):
            frame_copies += 1
        if memo is None:
            return original(obj)
        return original(obj, memo)

    monkeypatch.setattr(copy, "deepcopy", counting)
    for capacity in (32, 1024):
        rec = FlightRecorder(
            FlightRecorderConfig(capacity=capacity, pre_fault_frames=1, post_fault_frames=0),
        )
        for index in range(capacity + 5):
            rec.record(float(index), "archive", {"sample": {"values": [index, index + 1]}})
        rec.trigger_fault("archive boundary")
        slots = CountedSlots(rec._slots)
        rec._slots = slots
        frame_copies = 0
        window = rec.export_window()
        assert slots.visits == 1
        expected = capacity + 4
        assert [frame.seq for frame in window] == [expected]
        assert frame_copies == 1
        window[0].payload["sample"]["values"][0] = -1
        again = rec.export_window()
        assert again[0].payload["sample"]["values"][0] == expected


@pytest.mark.parametrize("rows", [
    [{2: 1, 10: 2}],
    ({2: 1, 10: 2},),
    [({"values": ({2: 1, "2": 2},)},)],
])
def test_archive_rejects_numeric_keys_in_sequences_before_recording(rows) -> None:
    rec = _one_frame_recorder()
    before = rec.dump()
    with pytest.raises(ValueError, match="mapping keys"):
        rec.record(1.0, "archive", {"rows": rows}, fault_flag=True)
    assert rec.dump() == before
    assert rec.count == 0
    rec.record(1.0, "archive", {"rows": ({"2": 1, "10": 2},)}, fault_flag=True)
    restored = FlightDump.from_json(rec.dump_json())
    assert restored.frames[0].seq == 0
    assert restored.frames[0].payload == {"rows": [{"2": 1, "10": 2}]}
