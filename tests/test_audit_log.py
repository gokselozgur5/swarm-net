"""Unit tests for hash-chained tamper-evident mission audit trail."""

import copy
import json
import threading
from dataclasses import replace

from swarm_net.audit_log import ARCHIVE_RECEIPT_VERSION, GENESIS_HASH, AuditEntry, MissionAuditLog, compute_entry_hash

EMPTY_ARCHIVE_DIGEST = "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"


def test_receipt_describes_one_revision_during_append(monkeypatch):
    log = MissionAuditLog()
    log.append("reading", "archive", {"text": "first\nline"})
    serialize = log.to_jsonl
    before = MissionAuditLog.from_jsonl(serialize())
    serialized = threading.Event()
    appended = threading.Event()
    receipts = []

    def paused_serialization():
        raw = serialize()
        serialized.set()
        assert appended.wait(timeout=5)
        return raw

    monkeypatch.setattr(log, "to_jsonl", paused_serialization)
    worker = threading.Thread(target=lambda: receipts.append(log.archive_receipt()))
    worker.start()
    try:
        assert serialized.wait(timeout=5)
        log.append("reading", "archive", {"value": 2})
    finally:
        appended.set()
        worker.join(timeout=5)
    assert len(receipts) == 1
    assert before.verify_archive(receipts[0]) is None
    assert MissionAuditLog.from_jsonl(serialize()).verify_archive(receipts[0]) == "count"


def test_append_and_verify_chain():
    log = MissionAuditLog()
    e0 = log.append("MISSION_START", "coordinator", {"mission": "alpha"}, timestamp="2026-01-01T00:00:00Z")
    e1 = log.append("WAYPOINT_SET", "drone-1", {"lat": 41.0, "lon": 29.0}, timestamp="2026-01-01T00:00:05Z")

    assert e0.seq == 0
    assert e0.prev_hash == GENESIS_HASH
    assert e1.seq == 1
    assert e1.prev_hash == e0.entry_hash
    assert log.verify() == (True, None)


def test_tamper_detection_payload_and_prev_hash():
    log = MissionAuditLog()
    log.append("ARM", "drone-1", {"armed": True}, timestamp="2026-01-01T00:00:00Z")
    log.append("TAKEOFF", "drone-1", {"alt_m": 10}, timestamp="2026-01-01T00:00:02Z")

    # Mutate payload of entry 0
    log._entries[0] = replace(log._entries[0], payload={"armed": False})
    assert log.verify() == (False, 0)

    # Restore entry 0, break prev_hash link on entry 1
    log2 = MissionAuditLog()
    log2.append("ARM", "drone-1", {"armed": True}, timestamp="2026-01-01T00:00:00Z")
    log2.append("TAKEOFF", "drone-1", {"alt_m": 10}, timestamp="2026-01-01T00:00:02Z")
    log2._entries[1] = replace(log2._entries[1], prev_hash="f" * 64)
    assert log2.verify() == (False, 1)


def test_from_jsonl_keeps_unicode_line_separator_inside_a_string():
    log = MissionAuditLog()
    label = "pad\u2028bay"
    log.append("NOTE", "operator", {"display": label}, timestamp="2026-01-01T00:00:00Z")
    log.append("NOTE", "operator", {"display": "next"}, timestamp="2026-01-01T00:00:01Z")
    rows = [
        json.dumps(entry.to_dict(), sort_keys=True, ensure_ascii=False) for entry in log.entries
    ]
    escaped = MissionAuditLog.from_jsonl(log.to_jsonl())
    assert escaped.entries[0].payload["display"] == label
    for ending in ("\n", "\r\n"):
        restored = MissionAuditLog.from_jsonl(ending.join(rows) + ending)
        assert restored.verify() == (True, None)
        assert [entry.entry_hash for entry in restored.entries] == [
            entry.entry_hash for entry in log.entries
        ]
        assert restored.entries[0].payload["display"] == label


def test_jsonl_roundtrip():
    log = MissionAuditLog()
    log.append("TASK_ASSIGN", "coordinator", {"target": "zone-b"}, timestamp="2026-01-01T00:00:00Z")
    log.append("TASK_DONE", "drone-2", {"status": "ok"}, timestamp="2026-01-01T00:01:00Z")

    raw = log.to_jsonl()
    restored = MissionAuditLog.from_jsonl(raw)
    assert restored.verify() == (True, None)
    assert len(restored.entries) == 2
    assert restored.entries[1].actor == "drone-2"


def test_append_isolates_nested_payload_from_caller_mutation():
    log = MissionAuditLog()
    payload = {"nested": {"armed": True}, "waypoints": [1, 2]}
    entry = log.append("MISSION_UPDATE", "coordinator", payload, timestamp="2026-01-01T00:00:00Z")

    payload["nested"]["armed"] = False
    payload["waypoints"].append(3)

    assert entry.payload == {"nested": {"armed": True}, "waypoints": [1, 2]}
    assert log.verify() == (True, None)


def test_append_return_value_mutation_does_not_affect_log():
    log = MissionAuditLog()
    entry = log.append("ARM", "drone-1", {"nested": {"armed": True}}, timestamp="2026-01-01T00:00:00Z")
    before_jsonl = log.to_jsonl()

    entry.payload["nested"]["armed"] = False

    assert log.to_jsonl() == before_jsonl
    assert log.verify() == (True, None)


def test_entries_mutation_does_not_affect_log():
    log = MissionAuditLog()
    log.append("ARM", "drone-1", {"nested": {"armed": True}}, timestamp="2026-01-01T00:00:00Z")
    before_jsonl = log.to_jsonl()

    log.entries[0].payload["nested"]["armed"] = False

    assert log.to_jsonl() == before_jsonl
    assert log.verify() == (True, None)


def test_matching_archive_receipt_verifies():
    log = MissionAuditLog()
    log.append("MISSION_START", "coordinator", {"mission": "alpha"}, timestamp="2026-01-01T00:00:00Z")
    log.append("WAYPOINT_SET", "drone-1", {"lat": 41.0}, timestamp="2026-01-01T00:00:05Z")
    assert log.verify_archive(log.archive_receipt()) is None


def test_other_revision_receipt_mismatches():
    first = MissionAuditLog()
    first.append("ARM", "drone-1", {"armed": True}, timestamp="2026-01-01T00:00:00Z")
    other = MissionAuditLog()
    other.append("ARM", "drone-1", {"armed": False}, timestamp="2026-01-01T00:00:00Z")
    assert first.verify() == (True, None)
    assert other.verify() == (True, None)
    assert first.verify_archive(other.archive_receipt()) == "digest"


def test_empty_receipt_and_version_count_digest_mismatches():
    empty = MissionAuditLog()
    receipt = empty.archive_receipt()
    assert receipt.version == ARCHIVE_RECEIPT_VERSION
    assert receipt.entry_count == 0
    assert receipt.digest == EMPTY_ARCHIVE_DIGEST
    assert empty.verify_archive(receipt) is None
    assert empty.verify_archive(replace(receipt, version=2)) == "version"
    log = MissionAuditLog()
    log.append("ARM", "drone-1", {}, timestamp="2026-01-01T00:00:00Z")
    good = log.archive_receipt()
    assert log.verify() == (True, None)
    assert log.verify_archive(replace(good, entry_count=0)) == "count"
    assert log.verify_archive(replace(good, digest="0" * 64)) == "digest"


def test_count_and_read_copy_only_the_requested_entry(monkeypatch):
    log = MissionAuditLog()
    log.append("ARM", "drone-1", {"nested": {"armed": True}}, timestamp="2026-01-01T00:00:00Z")
    log.append("TAKEOFF", "drone-1", {"nested": {"alt_m": 10}}, timestamp="2026-01-01T00:00:02Z")
    stored = log.to_jsonl()
    copied = []
    real_deepcopy = copy.deepcopy

    def spy(obj, memo=None):
        if isinstance(obj, AuditEntry):
            copied.append(obj.seq)
        if memo is None:
            return real_deepcopy(obj)
        return real_deepcopy(obj, memo)

    monkeypatch.setattr("swarm_net.audit_log.copy.deepcopy", spy)
    assert log.count() == 2
    assert copied == []
    last = log.read(-1)
    assert copied == [1]
    assert last.event_type == "TAKEOFF"
    last.payload["nested"]["alt_m"] = 99
    assert log.to_jsonl() == stored
    assert log._entries[1].payload == {"nested": {"alt_m": 10}}
    assert log._entries[0].payload == {"nested": {"armed": True}}


def test_overlapping_appends_assign_distinct_sequences(monkeypatch):
    log = MissionAuditLog()
    first_hashing = threading.Event()
    release_first = threading.Event()
    gate = threading.Lock()
    seen = {"n": 0}

    def hashing(seq, timestamp, event_type, actor, payload, prev_hash):
        with gate:
            seen["n"] += 1
            pause = seen["n"] == 1
        if pause:
            first_hashing.set()
            release_first.wait(timeout=2)
        return compute_entry_hash(seq, timestamp, event_type, actor, payload, prev_hash)

    monkeypatch.setattr("swarm_net.audit_log.compute_entry_hash", hashing)
    results = [None, None]

    def append_one(index: int, mark: str) -> None:
        results[index] = log.append(
            "DISPLAY", "operator", {"mark": mark}, timestamp="2026-01-01T00:00:00Z"
        )

    first = threading.Thread(target=append_one, args=(0, "a"))
    second = threading.Thread(target=append_one, args=(1, "b"))
    first.start()
    assert first_hashing.wait(timeout=2)
    second.start()
    second.join(timeout=0.5)
    release_first.set()
    first.join(timeout=2)
    second.join(timeout=2)
    assert not first.is_alive() and not second.is_alive()
    assert {entry.seq for entry in results} == {0, 1}
    assert {entry.payload["mark"] for entry in results} == {"a", "b"}
    assert log.verify() == (True, None)


def test_numeric_keys_survive_jsonl_roundtrip():
    log = MissionAuditLog()
    log.append("COUNT", "operator", {"counts": {2: "two", 10: "ten"}}, timestamp="2026-01-01T00:00:00Z")
    assert log.verify() == (True, None)
    restored = MissionAuditLog.from_jsonl(log.to_jsonl())
    assert restored.verify() == (True, None)
    assert restored.read(0).payload == {"counts": {"2": "two", "10": "ten"}}


def test_ambiguous_numeric_keys_are_not_appended():
    log = MissionAuditLog()
    log.append("ARM", "drone-1", {"armed": True}, timestamp="2026-01-01T00:00:00Z")
    try:
        log.append("COUNT", "operator", {"counts": {2: "two", "2": "text"}}, timestamp="2026-01-01T00:00:01Z")
    except ValueError:
        pass
    else:
        raise AssertionError("expected ambiguous keys")
    assert log.count() == 1
    assert log.verify() == (True, None)


def _reject_non_finite(_token: str) -> None:
    raise ValueError("non-finite JSON number")


def test_non_finite_payload_is_rejected_before_append():
    log = MissionAuditLog()
    prior = {"display": {"reading": 0.0, "note": None}}
    log.append("NOTE", "operator", prior, timestamp="2026-01-01T00:00:00Z")
    stored = log.to_jsonl()
    for reading in (float("nan"), float("inf"), float("-inf")):
        payload = {"display": {"reading": reading, "note": None}}
        try:
            log.append("NOTE", "operator", payload, timestamp="2026-01-01T00:00:01Z")
        except ValueError:
            pass
        else:
            raise AssertionError("expected non-finite rejection")
        assert log.count() == 1
        assert log.to_jsonl() == stored
    finite = {"display": {"reading": 1.25, "note": None}}
    log.append("NOTE", "operator", finite, timestamp="2026-01-01T00:00:02Z")
    raw = log.to_jsonl()
    rows = [
        json.loads(line, parse_constant=_reject_non_finite)
        for line in raw.split("\n")
        if line
    ]
    assert rows[1]["payload"] == finite
    restored = MissionAuditLog.from_jsonl(raw)
    assert restored.verify() == (True, None)
    assert restored.read(1).payload == finite


def test_concurrent_append_and_verify_archive(monkeypatch):
    log = MissionAuditLog()
    log.append("NOTE", "drone-1", {"i": 0}, timestamp="2026-01-01T00:00:00Z")
    started = threading.Event()
    release = threading.Event()

    def probing_hash(*args, **kwargs):
        started.set()
        assert release.wait(timeout=2)
        return compute_entry_hash(*args, **kwargs)

    monkeypatch.setattr("swarm_net.audit_log.compute_entry_hash", probing_hash)
    held: list[bool] = []

    def watcher() -> None:
        assert started.wait(timeout=2)
        acquired = log._append_lock.acquire(blocking=False)
        held.append(acquired)
        if acquired:
            log._append_lock.release()
        release.set()

    worker = threading.Thread(target=watcher)
    worker.start()
    log.verify()
    worker.join(timeout=2)
    assert held == [False]
    errors: list[BaseException] = []

    def append_events() -> None:
        try:
            for i in range(12):
                log.append("NOTE", "a", {"i": i}, timestamp="2026-01-01T00:00:01Z")
        except BaseException as exc:
            errors.append(exc)

    def read_archive() -> None:
        try:
            for _ in range(12):
                assert log.verify_archive(log.archive_receipt()) != "chain"
                log.entries, log.read(0), log.to_jsonl()
        except BaseException as exc:
            errors.append(exc)

    workers = [threading.Thread(target=fn) for fn in (append_events, read_archive, append_events, read_archive)]
    for worker in workers:
        worker.start()
    for worker in workers:
        worker.join(timeout=10)
    assert not errors and log.verify() == (True, None)


def test_archive_verification_requires_intact_chain():
    log = MissionAuditLog()
    log.append("ARM", "drone-1", {"armed": True}, timestamp="2026-01-01T00:00:00Z")
    log._entries[0] = replace(log._entries[0], payload={"armed": False})
    assert log.verify_archive(log.archive_receipt()) == "chain"


def test_legacy_nonfinite_entry_reports_its_chain_index():
    raw = (
        '{"actor": "archive", "entry_hash": '
        '"11b2dbcb97e8c4b063994a02a0c5d3f5167022c2c1b66403141d28466220dd18", "event_type": '
        '"reading", "payload": {"value": 5}, "prev_hash": '
        '"0000000000000000000000000000000000000000000000000000000000000000", "seq": 0, '
        '"timestamp": "2026-01-01"}'
        "\n"
        '{"actor": "archive", "entry_hash": '
        '"87e4d153d166b6d72f415dc9980c15ff643819e5c37ac76dae9beb2f24b19d97", "event_type": '
        '"reading", "payload": {"value": NaN}, "prev_hash": '
        '"11b2dbcb97e8c4b063994a02a0c5d3f5167022c2c1b66403141d28466220dd18", "seq": 1, '
        '"timestamp": "2026-01-01"}'
    )
    finite = MissionAuditLog.from_jsonl(raw.splitlines()[0])
    receipt = finite.archive_receipt()
    assert finite.verify_archive(receipt) is None
    legacy = MissionAuditLog.from_jsonl(raw)
    assert legacy.verify() == (False, 1)
    assert legacy.verify_archive(receipt) == "chain"
