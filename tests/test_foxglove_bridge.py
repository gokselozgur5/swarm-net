"""Unit tests for Foxglove / rosbridge WebSocket JSON topic publisher."""

import json
import unittest
from pathlib import Path

from swarm_net.foxglove_bridge import (
    FoxgloveBridge,
    FoxgloveTopicConfig,
    serialize_telemetry,
)
from swarm_net.jamming import JamZone
from swarm_net.models import DroneState, Task, Vec3
from swarm_net.telemetry import TelemetrySnapshot


class TestFoxgloveBridge(unittest.TestCase):
    def setUp(self) -> None:
        self.bridge = FoxgloveBridge(FoxgloveTopicConfig(frame_id="world"))
        self.drones = [
            DroneState("d1", Vec3(1.0, 2.0, 3.0), battery=87.5, active_task_id="t1"),
        ]
        self.tasks = [Task("t1", Vec3(10.0, 0.0, 5.0), priority=2, assigned_to="d1")]
        self.zones = [JamZone("jz1", Vec3(5.0, 5.0, 0.0), radius=20.0, peak_loss=0.9)]
        self.telemetry = TelemetrySnapshot(1.5, 1, 1, 0, 1, 0, 0.0, 87.5, 1.0)

    def test_advertise_all(self) -> None:
        ads = self.bridge.advertise_all()
        self.assertEqual(len(ads), 4)
        self.assertTrue(all(a["op"] == "advertise" for a in ads))
        self.assertEqual(ads[0]["topic"], "/swarm/poses")

    def test_publish_frame_and_json_lines(self) -> None:
        lines = self.bridge.to_json_lines(
            self.drones, self.tasks, self.zones, self.telemetry
        )
        self.assertEqual(len(lines), 4)
        parsed = [json.loads(line) for line in lines]
        self.assertEqual(parsed[0]["msg"]["header"]["frame_id"], "world")
        self.assertEqual(set(parsed[0]["msg"]["poses"][0].keys()), {"position", "orientation"})
        self.assertEqual(parsed[1]["msg"]["markers"][0]["text"], "t1")
        self.assertEqual(parsed[2]["msg"]["markers"][0]["text"], "jz1")
        self.assertEqual(json.loads(parsed[3]["msg"]["data"])["avg_battery"], 87.5)

    def test_publish_payloads_match_advertised_ros_schemas(self) -> None:
        advertised = {a["topic"]: a["type"] for a in self.bridge.advertise_all()}
        published = self.bridge.publish_frame(
            self.drones, self.tasks, self.zones, self.telemetry
        )
        schema_keys = {
            "geometry_msgs/PoseArray": {"header", "poses"},
            "visualization_msgs/MarkerArray": {"markers"},
            "std_msgs/String": {"data"},
        }
        for pub in published:
            msg_type = advertised[pub["topic"]]
            msg = pub["msg"]
            self.assertEqual(set(msg.keys()), schema_keys[msg_type])
            if msg_type == "geometry_msgs/PoseArray":
                for pose in msg["poses"]:
                    self.assertEqual(set(pose.keys()), {"position", "orientation"})
            elif msg_type == "std_msgs/String":
                self.assertIsInstance(msg["data"], str)
                self.assertIn("avg_battery", json.loads(msg["data"]))

    def test_publish_frame_without_telemetry(self) -> None:
        msgs = self.bridge.publish_frame(self.drones)
        self.assertEqual(len(msgs), 3)

    def test_sample_layout_matches_bridge_schema(self) -> None:
        root = Path(__file__).resolve().parents[1]
        layout = json.loads((root / "foxglove/swarm-net-layout.json").read_text())
        readme = (root / "foxglove/extension/README.md").read_text()
        topics = {item["topic"] for item in FoxgloveBridge().advertise_all()}
        sample = serialize_telemetry(self.telemetry)
        numeric = {
            key
            for key, value in sample.items()
            if isinstance(value, (int, float)) and not isinstance(value, bool)
        }
        configs = layout["configById"]
        self.assertTrue(set(configs["3D!swarm"]["topics"]) <= topics)
        self.assertIn(configs["RawMessages!state"]["topicPath"], topics)
        for plot in configs["Plot!telemetry"]["paths"]:
            if not plot.get("enabled", True):
                continue
            topic, _, field = plot["value"].partition(".")
            self.assertIn(topic, topics)
            self.assertIn(field, numeric)
        self.assertIn("reference sample: FoxgloveBridge", readme)
        self.assertIn("serialize_telemetry", readme)


if __name__ == "__main__":
    unittest.main()
