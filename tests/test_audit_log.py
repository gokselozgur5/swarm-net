"""Unit tests for hash-chained tamper-evident mission audit trail."""

import copy
from dataclasses import replace

from swarm_net.audit_log import ARCHIVE_RECEIPT_VERSION, GENESIS_HASH, AuditEntry, MissionAuditLog

EMPTY_ARCHIVE_DIGEST = "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"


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


def test_archive_verification_requires_intact_chain():
    log = MissionAuditLog()
    log.append("ARM", "drone-1", {"armed": True}, timestamp="2026-01-01T00:00:00Z")
    log._entries[0] = replace(log._entries[0], payload={"armed": False})
    assert log.verify_archive(log.archive_receipt()) == "chain"
