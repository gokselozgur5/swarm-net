"""Unit tests for Foxglove / rosbridge WebSocket JSON topic publisher."""

import json
import unittest

from swarm_net.foxglove_bridge import FoxgloveBridge, FoxgloveTopicConfig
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
        self.assertEqual(parsed[0]["msg"]["poses"][0]["drone_id"], "d1")
        self.assertEqual(parsed[1]["msg"]["tasks"][0]["task_id"], "t1")
        self.assertEqual(parsed[2]["msg"]["jam_zones"][0]["zone_id"], "jz1")
        self.assertEqual(parsed[3]["msg"]["avg_battery"], 87.5)

    def test_publish_frame_without_telemetry(self) -> None:
        msgs = self.bridge.publish_frame(self.drones)
        self.assertEqual(len(msgs), 3)


if __name__ == "__main__":
    unittest.main()
