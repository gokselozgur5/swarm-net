"""Unit tests for GhostMeshAdapter wire codec and frame bridging."""

import unittest

from swarm_net.ghostmesh_adapter import (
    FRAME_BEACON,
    FRAME_TASK,
    GhostMeshAdapter,
    decode_wire_frame,
    encode_wire_frame,
)
from swarm_net.models import DroneState, Task, Vec3


class TestGhostMeshAdapter(unittest.TestCase):
    """Verify round-trip encoding, decoding, and error handling."""

    def test_drone_state_beacon_roundtrip(self) -> None:
        adapter = GhostMeshAdapter()
        drone = DroneState("uav-1", Vec3(1.2345, 2.5, 10.0), battery=87.6, neighbors={"uav-3", "uav-2"})
        raw = adapter.encode_drone_state(drone)
        beacon = adapter.decode_beacon(raw)
        self.assertEqual(beacon.node_id, "uav-1")
        self.assertEqual(beacon.pos, (1.234, 2.5, 10.0))
        self.assertEqual(beacon.seq, 1)
        self.assertEqual(beacon.neighbors, ("uav-2", "uav-3"))

    def test_task_frame_roundtrip(self) -> None:
        adapter = GhostMeshAdapter()
        task = Task("t-42", Vec3(50.0, 60.0, 15.0), priority=3, assigned_to="uav-2", completed=True)
        raw = adapter.encode_task(task)
        frame = adapter.decode_task(raw)
        self.assertEqual(frame.task_id, "t-42")
        self.assertEqual(frame.priority, 3)
        self.assertEqual(frame.assigned_to, "uav-2")
        self.assertTrue(frame.completed)

    def test_invalid_magic_raises(self) -> None:
        with self.assertRaises(ValueError):
            decode_wire_frame(b'{"magic":"BAD","type":"beacon","data":{}}')

    def test_rust_beacon_fixture_decodes_and_python_emits_gm01_header(self) -> None:
        # Shared hex fixture from Rust BeaconAdapter::build_beacon(7, 1).encode().
        rust_beacon_hex = "474d3031010100000007000000010000"
        adapter = GhostMeshAdapter()
        beacon = adapter.decode_beacon(bytes.fromhex(rust_beacon_hex))
        self.assertEqual(beacon.node_id, "7")
        self.assertEqual(beacon.seq, 1)

        raw = adapter.encode_drone_state(DroneState("d7", Vec3(1.0, 2.0, 3.0)))
        self.assertEqual(raw[:6], b"GM01\x01\x01")
        self.assertEqual(len(raw), 16 + int.from_bytes(raw[14:16], "big"))

    def test_decode_beacon_rejects_malformed_fields_with_value_error(self) -> None:
        adapter = GhostMeshAdapter()
        base = {"node_id": "u", "pos": [1, 2, 3], "battery": 80, "alive": True, "seq": 1}
        bad_payloads = [
            {},
            {**base, "pos": [1]},
            {**base, "pos": 5},
            {**base, "pos": [float("nan"), 0.0, 0.0]},
            {**base, "node_id": None},
            {**base, "battery": None},
            {**base, "alive": "false"},
            {**base, "alive": [False]},
            {**base, "seq": 1.9},
            {**base, "neighbors": 5},
        ]
        for payload in bad_payloads:
            with self.subTest(payload=payload):
                with self.assertRaises(ValueError):
                    adapter.decode_beacon(encode_wire_frame(FRAME_BEACON, payload))

    def test_decode_task_rejects_malformed_fields_with_value_error(self) -> None:
        adapter = GhostMeshAdapter()
        base = {"task_id": "t1", "target": [1, 2, 3], "priority": 1, "assigned_to": None, "completed": False}
        bad_payloads = [
            {},
            {**base, "target": [1]},
            {**base, "target": [1, float("nan"), 3]},
            {**base, "task_id": None},
            {**base, "priority": 1.5},
            {**base, "assigned_to": 5},
            {**base, "assigned_to": ["x"]},
            {**base, "completed": "false"},
            {**base, "completed": [False]},
        ]
        for payload in bad_payloads:
            with self.subTest(payload=payload):
                with self.assertRaises(ValueError):
                    adapter.decode_task(encode_wire_frame(FRAME_TASK, payload))

    def test_decode_wire_frame_rejects_empty_task_payload(self) -> None:
        import struct

        raw = struct.pack(">4sBBIIH", b"GM01", 1, 3, 1, 1, 0)
        with self.assertRaises(ValueError):
            decode_wire_frame(raw)

    def test_rust_heartbeat_fixture_decodes(self) -> None:
        # Rust WireFrame { kind: Heartbeat, sender_id: 7, seq: 10, payload: [] }.
        rust_heartbeat_hex = "474d30310102000000070000000a0000"
        frame_type, data = decode_wire_frame(bytes.fromhex(rust_heartbeat_hex))
        self.assertEqual(frame_type, "heartbeat")
        self.assertEqual(data["node_id"], "7")
        self.assertEqual(data["seq"], 10)

    def test_decode_wire_frame_maps_json_recursion_error_to_value_error(self) -> None:
        import struct

        nested = ("[" * 10000 + "]" * 10000).encode("utf-8")
        header = struct.pack(">4sBBIIH", b"GM01", 1, 3, 1, 1, len(nested))
        with self.assertRaises(ValueError):
            decode_wire_frame(header + nested)

    def test_encode_wire_frame_rejects_non_finite_floats(self) -> None:
        for bad in (float("nan"), float("inf"), float("-inf")):
            with self.subTest(bad=bad):
                with self.assertRaises(ValueError):
                    encode_wire_frame(FRAME_BEACON, {"node_id": "d1", "battery": bad})
