"""Unit tests for blackbox flight recorder and deterministic JSONL replay."""

import json
from pathlib import Path

import pytest

from swarm_net.models import DroneState, Vec3
from swarm_net.replay import FlightRecorder, FlightReplayer, ReplayFrame


def _rejection(path: Path) -> str:
    try:
        list(FlightReplayer(path).frames())
    except ValueError as exc:
        return str(exc)
    raise AssertionError("expected invalid field")


def _sample_drones() -> dict[str, DroneState]:
    return {
        "d2": DroneState("d2", Vec3(2.0, 3.0, 4.0), battery=85.5, neighbors={"d1"}),
        "d1": DroneState("d1", Vec3(0.0, 1.0, 2.0), active_task_id="t1"),
    }


def test_record_and_replay_roundtrip(tmp_path: Path) -> None:
    log_path = tmp_path / "flight.jsonl"
    drones = _sample_drones()
    with FlightRecorder(log_path) as rec:
        rec.record(0, drones, events=[{"type": "takeoff"}])
        rec.record(1, drones)

    frames = FlightReplayer(log_path).load()
    assert len(frames) == 2
    assert frames[0].tick == 0
    assert frames[0].events == [{"type": "takeoff"}]
    assert frames[0].drones["d2"].neighbors == {"d1"}
    assert frames[1].drones["d1"].active_task_id == "t1"


def test_deterministic_bytes_and_seek(tmp_path: Path) -> None:
    p1 = tmp_path / "run1.jsonl"
    p2 = tmp_path / "run2.jsonl"
    drones = _sample_drones()
    for p in (p1, p2):
        with FlightRecorder(p) as rec:
            rec.record(10, drones)
            rec.record(20, drones)

    assert p1.read_text(encoding="utf-8") == p2.read_text(encoding="utf-8")
    replayer = FlightReplayer(p1)
    assert replayer.matches(p2)
    assert replayer.seek(20) is not None
    assert replayer.seek(99) is None


def test_reopen_reads_only_the_tail_of_a_large_recording(tmp_path: Path) -> None:
    import tracemalloc

    path = tmp_path / "records.jsonl"
    record = b'{"tick":0,"events":[],"drones":{}}\n'
    with path.open("wb") as stream:
        for _ in range(128):
            stream.write(record * 1024)
    for tail in (b"", record[:-2] + b' ,"label":"' + b"x" * 20000 + b'"}'):
        with path.open("ab") as stream:
            stream.write(tail)
        tracemalloc.start()
        try:
            before, _ = tracemalloc.get_traced_memory()
            tracemalloc.reset_peak()
            with FlightRecorder(path):
                pass
            _, peak = tracemalloc.get_traced_memory()
        finally:
            tracemalloc.stop()
        assert peak - before < 512 * 1024
        with path.open("rb") as stream:
            stream.seek(-1, 2)
            assert stream.read() == b"\n"


def test_append_after_record_without_trailing_newline(tmp_path: Path) -> None:
    log_path = tmp_path / "flight.jsonl"
    log_path.write_text('{"drones":{},"events":[],"tick":0}', encoding="utf-8")
    with FlightRecorder(log_path) as rec:
        rec.record(1, {})

    frames = FlightReplayer(log_path).load()
    assert [frame.tick for frame in frames] == [0, 1]


def test_incomplete_final_record_is_left_unchanged(tmp_path: Path) -> None:
    log_path = tmp_path / "flight.jsonl"
    raw = b'{"tick":'
    log_path.write_bytes(raw)
    try:
        FlightRecorder(log_path)
    except ValueError as exc:
        assert "recovery" in str(exc).lower()
    else:
        raise AssertionError("expected recovery error")
    assert log_path.read_bytes() == raw


def test_reader_rejects_one_mistyped_field(tmp_path: Path) -> None:
    cases = (("tick", 1.9), ("events", "ok"))
    for name, bad in cases:
        log_path = tmp_path / f"{name}.jsonl"
        payload = {"tick": 1, "drones": {}, "events": [{"type": "ok"}]}
        payload[name] = bad
        log_path.write_text(json.dumps(payload) + "\n", encoding="utf-8")
        message = _rejection(log_path)
        assert name in message and "line 1" in message


def test_reader_rejects_non_boolean_alive(tmp_path: Path) -> None:
    log_path = tmp_path / "flight.jsonl"
    log_path.write_text(
        '{"drones":{"d1":{"alive":"yes","battery":1.0,"drone_id":"d1",'
        '"last_heartbeat":0,"position":[0,0,0]}},"events":[],"tick":1}\n',
        encoding="utf-8",
    )
    message = _rejection(log_path)
    assert "alive" in message and "line 1" in message


def test_false_alive_survives_reload(tmp_path: Path) -> None:
    log_path = tmp_path / "flight.jsonl"
    drones = {"d1": DroneState("d1", Vec3(0.0, 0.0, 0.0), alive=False)}
    with FlightRecorder(log_path) as rec:
        rec.record(1, drones)
    frame = next(FlightReplayer(log_path).frames())
    assert frame.drones["d1"].alive is False


class _FrameSource:
    def __init__(self, frames: list[ReplayFrame]) -> None:
        self._frames = iter(frames)
        self.requests = 0
        self.closed = False

    def __iter__(self) -> "_FrameSource":
        return self

    def __next__(self) -> ReplayFrame:
        self.requests += 1
        return next(self._frames)

    def close(self) -> None:
        self.closed = True


def _bind_frames(monkeypatch, *groups: list[ReplayFrame]) -> list[_FrameSource]:
    sources = [_FrameSource(group) for group in groups]
    pending = list(sources)

    def frames(_self: FlightReplayer) -> _FrameSource:
        return pending.pop(0)

    monkeypatch.setattr(FlightReplayer, "frames", frames)
    return sources


def test_matches_stops_at_first_differing_frame(monkeypatch) -> None:
    later = ReplayFrame(1, {})
    left, right = _bind_frames(
        monkeypatch, [ReplayFrame(0, {}), later], [ReplayFrame(2, {}), later]
    )
    assert FlightReplayer("left").matches("right") is False
    assert left.requests == 1 and right.requests == 1
    assert left.closed and right.closed


def test_matches_rejects_extra_frame_either_order(monkeypatch) -> None:
    head = ReplayFrame(0, {})
    extra = ReplayFrame(1, {})
    _bind_frames(monkeypatch, [head], [head, extra])
    assert FlightReplayer("short").matches("long") is False
    _bind_frames(monkeypatch, [head, extra], [head])
    assert FlightReplayer("long").matches("short") is False


def test_matches_accepts_equal_streams(monkeypatch) -> None:
    frames = [ReplayFrame(0, {}), ReplayFrame(1, {})]
    left, right = _bind_frames(monkeypatch, frames, list(frames))
    assert FlightReplayer("left").matches("right") is True
    assert left.closed and right.closed


def _reject_non_finite(_token: str) -> None:
    raise ValueError("non-finite JSON number")


def test_non_finite_event_does_not_extend_recording(tmp_path: Path) -> None:
    log_path = tmp_path / "flight.jsonl"
    with FlightRecorder(log_path) as rec:
        rec.record(0, {}, events=[{"display": {"reading": 0.0, "note": None}}])
        rec.flush()
        previous = log_path.read_bytes()
        for reading in (float("nan"), float("inf"), float("-inf")):
            try:
                rec.record(1, {}, events=[{"display": {"reading": reading, "note": None}}])
            except ValueError:
                pass
            else:
                raise AssertionError("expected non-finite rejection")
            rec.flush()
            assert log_path.read_bytes() == previous
        finite = [{"display": {"reading": 1.25, "note": None}}]
        rec.record(2, {}, events=finite)
        rec.flush()
    rows = [
        json.loads(line, parse_constant=_reject_non_finite)
        for line in log_path.read_text(encoding="utf-8").splitlines()
        if line
    ]
    assert [row["tick"] for row in rows] == [0, 2]
    assert rows[1]["events"] == finite
    assert rows[1]["drones"] == {}
    frames = FlightReplayer(log_path).load()
    assert frames[1].events == finite


def test_omitted_events_stay_empty(tmp_path: Path) -> None:
    log_path = tmp_path / "flight.jsonl"
    log_path.write_text('{"drones":{},"tick":2}\n', encoding="utf-8")
    frame = next(FlightReplayer(log_path).frames())
    assert frame.tick == 2
    assert frame.events == []


def test_matches_preserves_nested_json_types(tmp_path: Path) -> None:
    def write(name, reading):
        path = tmp_path / name
        with FlightRecorder(path) as recorder:
            recorder.record(0, {}, [{"nested": [reading]}])
        return path

    for boolean, number in ((True, 1), (False, 0)):
        left = write(f"left-{boolean}", {"value": boolean})
        right = write(f"right-{number}", {"value": number})
        assert not FlightReplayer(left).matches(right)
        assert not FlightReplayer(right).matches(left)
    left = write("left", {"x": 1, "y": True})
    right = write("right", {"y": True, "x": 1.0})
    assert FlightReplayer(left).matches(right)


@pytest.mark.parametrize(("tick", "events", "field"), [
    (True, None, "tick"),
    (1.5, None, "tick"),
    (1, {}, "events"),
    (1, (), "events"),
    (1, [False], "events"),
])
def test_invalid_append_preserves_readable_frames(tmp_path, tick, events, field):
    path = tmp_path / "records.jsonl"
    with FlightRecorder(path) as recorder:
        recorder.record(0, {})
        recorder.flush()
        saved = path.read_bytes()
        with pytest.raises(ValueError, match=field):
            recorder.record(tick, {}, events)
        recorder.flush()
        assert path.read_bytes() == saved
        recorder.record(2, {}, [{"sample": 1}])
    frames = FlightReplayer(path).load()
    assert [(f.tick, f.events) for f in frames] == [(0, []), (2, [{"sample": 1}])]
    assert all(type(f.tick) is int for f in frames)


@pytest.mark.parametrize("field,value", [("battery", 50.0), ("last_heartbeat", 1.5), ("alive", False)])
def test_archive_scalars_round_trip_new_and_historical_rows(tmp_path, field, value):
    path = tmp_path / "rows.jsonl"
    row = _sample_drones()["d1"]
    wrapped = value
    for _ in range(16):
        wrapped = [(wrapped,)]
    with FlightRecorder(path) as recorder:
        for tick in (1, 2, 3):
            setattr(row, field, wrapped if tick == 2 else value)
            recorder.record(tick, {"d1": row})
            if tick == 2:
                assert getattr(row, field) is wrapped
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    assert rows[1]["drones"]["d1"][field] == value
    rows[1]["drones"]["d1"][field] = wrapped
    path.write_text("\n".join(map(json.dumps, rows)) + "\n")
    frames = FlightReplayer(path).load()
    assert [f.tick for f in frames] == [1, 2, 3]
    assert all(getattr(f.drones["d1"], field) == value for f in frames)


@pytest.mark.parametrize("field,bad", [("battery", [True]), ("last_heartbeat", []), ("alive", [0, 1])])
def test_bad_archive_scalar_preserves_previous_frame(tmp_path, field, bad):
    path = tmp_path / "rows.jsonl"
    row = _sample_drones()["d1"]
    with FlightRecorder(path) as recorder:
        recorder.record(0, {"d1": row})
        recorder.flush()
        saved = path.read_bytes()
        setattr(row, field, bad)
        with pytest.raises(ValueError, match=field):
            recorder.record(1, {"d1": row})
    assert path.read_bytes() == saved
    raw = json.loads(saved)
    raw["drones"]["d1"][field] = bad
    path.write_bytes(saved + json.dumps(raw).encode())
    with pytest.raises(ValueError, match=f"{field} on line 2"):
        FlightReplayer(path).load()


@pytest.mark.parametrize("field,bad", [
    ("neighbors", "d2"), ("neighbors", {"x": 1}), ("neighbors", [1]),
    ("drone_id", 5), ("active_task_id", 5), ("position", "123"),
    ("position", ["1", "2", "3"]), ("position", [0, 0, 0, 9]),
    ("battery", True), ("battery", "75"), ("last_heartbeat", "7"),
    ("last_heartbeat", False),
])
def test_bad_row_field_names_its_archive_line(tmp_path, field, bad):
    path = tmp_path / "row.jsonl"
    row = _sample_drones()["d1"]
    with FlightRecorder(path) as recorder:
        recorder.record(0, {"alias": row})
    saved = path.read_bytes()
    assert FlightReplayer(path).load()[0].drones["alias"].drone_id == "d1"
    raw = json.loads(saved)
    raw["drones"]["alias"][field] = bad
    path.write_bytes(saved + json.dumps(raw).encode())
    with pytest.raises(ValueError, match=rf"{field}.* on line 2"):
        FlightReplayer(path).load()


@pytest.mark.parametrize("field,value", [("neighbors", "d2"), ("neighbors", {1}),
                                         ("drone_id", 5), ("active_task_id", False)])
def test_bad_row_metadata_is_rejected_before_append(tmp_path, field, value):
    path = tmp_path / "row.jsonl"
    row = _sample_drones()["d1"]
    with FlightRecorder(path) as recorder:
        recorder.record(0, {"alias": row})
        recorder.flush()
        saved = path.read_bytes()
        setattr(row, field, value)
        with pytest.raises(ValueError, match=field):
            recorder.record(1, {"alias": row})
    assert path.read_bytes() == saved


@pytest.mark.parametrize("point", [
    [1, 2, 3], (1, 2, 3), {"z": 3, "x": 1, "y": 2},
    Vec3([((1,),)], 2, 3), [frozenset({(1, 2, 3)})],
])
def test_initial_position_uses_flat_archive_coordinates(tmp_path, point):
    path = tmp_path / "rows.jsonl"
    row = _sample_drones()["d1"]
    row.position = point
    with FlightRecorder(path) as recorder:
        recorder.record(0, {"d1": row})
    assert row.position is point
    raw = json.loads(path.read_bytes())
    assert raw["drones"]["d1"]["position"] == [1, 2, 3]
    raw["drones"]["d1"]["position"] = [[[[1]]], 2, 3]
    path.write_text(json.dumps(raw))
    assert FlightReplayer(path).load()[0].drones["d1"].position == Vec3(1., 2., 3.)


@pytest.mark.parametrize("bad", [[1, 2], {"x": 1, "z": 3}, [1, 2, float("inf")]])
def test_bad_archive_position_preserves_previous_frame(tmp_path, bad):
    path = tmp_path / "rows.jsonl"
    row = _sample_drones()["d1"]
    with FlightRecorder(path) as recorder:
        recorder.record(0, {"d1": row})
        recorder.flush()
        saved = path.read_bytes()
        row.position = bad
        with pytest.raises(ValueError, match="position"):
            recorder.record(1, {"d1": row})
    assert path.read_bytes() == saved
    raw = json.loads(saved)
    raw["drones"]["d1"]["position"] = bad
    path.write_bytes(saved + json.dumps(raw).encode())
    with pytest.raises(ValueError, match="position.*line 2"):
        FlightReplayer(path).load()


def test_initial_observation_wrappers_produce_identical_archives(tmp_path: Path) -> None:
    from swarm_net.sim import SwarmSimulation

    row = _sample_drones()["d1"]
    for raw_row in (row, [row], (row,)):
        mapping = {"d1": raw_row}
        for initial in (mapping, [mapping], (mapping,)):
            source = SwarmSimulation(initial, {}).drones
            path = tmp_path / "current.jsonl"
            path.unlink(missing_ok=True)
            with FlightRecorder(path) as recorder:
                for tick in (0, 1):
                    recorder.record(tick, source)
            if raw_row is row and initial is mapping:
                expected = path.read_bytes()
            assert path.read_bytes() == expected
            assert mapping["d1"] is raw_row
            assert [frame.tick for frame in FlightReplayer(path).load()] == [0, 1]


def test_empty_and_malformed_observation_collections(tmp_path: Path) -> None:
    path = tmp_path / "current.jsonl"
    with FlightRecorder(path) as recorder:
        for tick, empty in enumerate(({}, [{}], ({},))):
            recorder.record(tick, empty)
        recorder.flush()
        saved = path.read_bytes()
        for malformed in ([], {"sample": []}, {"sample": object()}):
            with pytest.raises(ValueError, match="observation"):
                recorder.record(3, malformed)
            recorder.flush()
            assert path.read_bytes() == saved
    assert [frame.drones for frame in FlightReplayer(path).load()] == [{}, {}, {}]


@pytest.mark.parametrize("field,getter,old,new", [
    ("battery", "charge", 40.0, 85.0),
    ("alive", "is_alive", True, False),
])
def test_getter_preserves_newer_publication(tmp_path, monkeypatch, field, getter, old, new):
    from concurrent.futures import ThreadPoolExecutor
    from threading import Event
    from swarm_net import models

    drone = DroneState("reader", Vec3(0, 0, 0))
    setattr(drone, field, old)
    captured, published = Event(), Event()
    original = models._opened_number

    def pause_after_read(value):
        captured.set()
        assert published.wait(5)
        return original(value)

    with monkeypatch.context() as patch, ThreadPoolExecutor(max_workers=1) as pool:
        patch.setattr(models, "_opened_number", pause_after_read)
        result = pool.submit(getattr(drone, getter))
        try:
            assert captured.wait(5)
            setattr(drone, field, new)
        finally:
            published.set()
        assert result.result() == old
    assert getattr(drone, field) == new
    path = tmp_path / "observations.jsonl"
    with FlightRecorder(path) as recorder:
        recorder.record(0, {"reader": drone})
    assert getattr(FlightReplayer(path).load()[0].drones["reader"], field) == new


def test_flight_log_keeps_drone_velocity(tmp_path: Path) -> None:
    still = tmp_path / "still.jsonl"
    moving = tmp_path / "moving.jsonl"
    pose = Vec3(0.0, 0.0, 0.0)
    with FlightRecorder(still) as recorder:
        recorder.record(0, {"d1": DroneState("d1", pose, velocity=Vec3(0.0, 0.0, 0.0))})
    with FlightRecorder(moving) as recorder:
        recorder.record(0, {"d1": DroneState("d1", pose, velocity=Vec3(2.0, 0.0, 0.0))})

    assert still.read_bytes() != moving.read_bytes()
    loaded = FlightReplayer(moving).load()[0].drones["d1"].velocity
    assert loaded == Vec3(2.0, 0.0, 0.0)
    assert FlightReplayer(moving).matches(still) is False

    legacy = tmp_path / "legacy.jsonl"
    legacy.write_text(
        '{"drones":{"d1":{"alive":true,"battery":100.0,"drone_id":"d1",'
        '"last_heartbeat":0.0,"neighbors":[],"position":[0.0,0.0,0.0]}},"events":[],"tick":0}\n',
        encoding="utf-8",
    )
    assert FlightReplayer(legacy).load()[0].drones["d1"].velocity == Vec3(0.0, 0.0, 0.0)
