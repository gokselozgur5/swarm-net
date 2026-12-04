"""Unit tests for live Foxglove WebSocket server payloads and mission hook."""

import json
import unittest

from swarm_net.foxglove_live_server import (
    SCENE_SCHEMA,
    TF_SCHEMA,
    _scene_payload,
    _tf_payload,
    build_mission_state,
)


class TestFoxgloveLiveServer(unittest.TestCase):
    def test_schemas_are_valid_json(self) -> None:
        scene = json.loads(SCENE_SCHEMA)
        tf = json.loads(TF_SCHEMA)
        self.assertIn("entities", scene["properties"])
        self.assertIn("transforms", tf["properties"])

    def test_tf_payload_world_to_map(self) -> None:
        data = json.loads(_tf_payload().decode("utf-8"))
        self.assertEqual(len(data["transforms"]), 1)
        self.assertEqual(data["transforms"][0]["parent_frame_id"], "world")
        self.assertEqual(data["transforms"][0]["child_frame_id"], "map")

    def test_scene_payload_has_eight_drones(self) -> None:
        state = build_mission_state("recon")
        data = json.loads(_scene_payload(12.0, state).decode("utf-8"))
        self.assertEqual(len(data["entities"]), 8)
        self.assertEqual(data["entities"][0]["id"], "drone-1")
        self.assertEqual(data["entities"][0]["frame_id"], "map")

    def test_mission_hook_returns_planner_state(self) -> None:
        state = build_mission_state("escort")
        self.assertEqual(state["goal"], "escort")
        self.assertIn(state["planner"], ("thor", "llm_planner"))


if __name__ == "__main__":
    unittest.main()
