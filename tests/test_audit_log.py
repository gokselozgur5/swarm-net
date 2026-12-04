"""Unit tests for hash-chained tamper-evident mission audit trail."""

from dataclasses import replace

from swarm_net.audit_log import GENESIS_HASH, MissionAuditLog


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
