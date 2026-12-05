"""Unit tests for live Foxglove WebSocket server payloads and mission hook."""

import asyncio
import inspect
import json
import math
import unittest
from http import HTTPStatus

from swarm_net.foxglove_live_server import (
    SCENE_SCHEMA,
    TF_SCHEMA,
    _scene_payload,
    _tf_payload,
    build_mission_state,
    main,
)
from swarm_net.service_auth import DEFAULT_LOOPBACK_HOST, foxglove_server_kwargs, resolve_service_token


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

    def test_scene_payload_clamps_velocity_on_target_change(self) -> None:
        state: dict = {"target_x": 0.0, "target_y": 0.0, "target_z": 4.0, "formation": "circle"}
        first = json.loads(_scene_payload(1.0, state).decode("utf-8"))
        state["target_x"] = 100.0
        state["target_y"] = 100.0
        state["formation"] = "line"
        dt = 0.2
        second = json.loads(_scene_payload(1.0 + dt, state).decode("utf-8"))
        for e0, e1 in zip(first["entities"], second["entities"]):
            p0 = e0["cubes"][0]["pose"]["position"]
            p1 = e1["cubes"][0]["pose"]["position"]
            disp = math.sqrt((p1["x"] - p0["x"]) ** 2 + (p1["y"] - p0["y"]) ** 2 + (p1["z"] - p0["z"]) ** 2)
            self.assertLessEqual(disp, 5.0 * dt + 1e-9)

    def test_main_defaults_to_loopback_bind(self) -> None:
        sig = inspect.signature(main)
        self.assertEqual(sig.parameters["host"].default, DEFAULT_LOOPBACK_HOST)

    def test_websocket_process_request_requires_bearer_token(self) -> None:
        token = resolve_service_token("ws-test-token")
        handler = foxglove_server_kwargs(token)["process_request"]

        async def run() -> tuple:
            bad = await handler("/", {})
            good = await handler("/", {"Authorization": f"Bearer {token}"})
            return bad, good

        bad, good = asyncio.run(run())
        self.assertEqual(bad[0], HTTPStatus.UNAUTHORIZED)
        self.assertIsNone(good)


if __name__ == "__main__":
    unittest.main()