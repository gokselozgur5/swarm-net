"""Unit tests for LLM mission planner and bounds validation."""

import json
import unittest
from unittest.mock import MagicMock, patch
from urllib import error as urlerror

from swarm_net.llm_planner import LLMPlanner, validate_mission_plan


class TestLLMPlanner(unittest.TestCase):
    """Tests for MissionPlan validation, offline parser, and HTTP backends."""

    def test_offline_parse_extracts_count_formation_and_coords(self) -> None:
        planner = LLMPlanner()
        plan = planner.plan("Deploy 6 drones in circle at 45m to (120, 240) and (-50, 80)")
        self.assertEqual(plan.drone_count, 6)
        self.assertEqual(plan.formation, "circle")
        self.assertEqual(len(plan.waypoints), 2)
        self.assertEqual(plan.waypoints[0].z, 45.0)
        self.assertEqual(plan.to_dict()["mission_name"], "offline-mission")

    def test_validate_rejects_out_of_bounds(self) -> None:
        base = {"mission_name": "m1", "drone_count": 4, "formation": "grid", "waypoints": [{"x": 0, "y": 0, "z": 10}]}
        with self.assertRaises(ValueError):
            validate_mission_plan({**base, "drone_count": 101})
        with self.assertRaises(ValueError):
            validate_mission_plan({**base, "formation": "spiral"})
        with self.assertRaises(ValueError):
            validate_mission_plan({**base, "waypoints": [{"x": 0, "y": 0, "z": 600}]})

    def test_http_backend_ollama_and_fallback_on_error(self) -> None:
        payload = {"message": {"content": json.dumps({"mission_name": "recon", "drone_count": 3, "formation": "line", "waypoints": [{"x": 10, "y": 20, "z": 50}]})}}
        mock_resp = MagicMock()
        mock_resp.read.return_value = json.dumps(payload).encode("utf-8")
        mock_resp.__enter__.return_value = mock_resp
        planner = LLMPlanner(endpoint="http://localhost:11434/api/chat")
        with patch("swarm_net.llm_planner.urlrequest.urlopen", return_value=mock_resp):
            plan = planner.plan("recon mission")
        self.assertEqual(plan.mission_name, "recon")
        self.assertEqual(plan.formation, "line")
        with patch("swarm_net.llm_planner.urlrequest.urlopen", side_effect=urlerror.URLError("down")):
            fallback = planner.plan("Deploy 5 drones in grid")
        self.assertEqual(fallback.drone_count, 5)

    def test_plan_passes_definite_endpoint_and_skips_when_unset(self) -> None:
        offline = LLMPlanner()
        with patch.object(offline, "_query_backend") as skipped:
            offline.plan("Deploy 4 drones in grid")
        skipped.assert_not_called()
        body = {
            "mission_name": "recon",
            "drone_count": 3,
            "formation": "line",
            "waypoints": [{"x": 10, "y": 20, "z": 50}],
        }
        planner = LLMPlanner(endpoint="http://127.0.0.1:9/api/chat/")
        with patch.object(planner, "_query_backend", return_value=body) as query:
            plan = planner.plan("recon mission")
        query.assert_called_once_with("recon mission", "http://127.0.0.1:9/api/chat")
        self.assertEqual(plan.mission_name, "recon")


if __name__ == "__main__":
    unittest.main()
