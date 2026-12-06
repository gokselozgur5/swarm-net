"""Contract tests for Thor OpenAI-compatible LLM planner and offline fallback."""

import json
import unittest
from unittest.mock import MagicMock, patch
from urllib import error as urlerror

from swarm_net.llm_planner import LLMPlanner

THOR_ENDPOINT = "http://192.168.88.55:11434/v1/chat/completions"
THOR_HTTPS_ENDPOINT = "https://192.168.88.55:11434/v1/chat/completions"
THOR_MODEL = "qwen3-coder:30b"


def _mock_openai_response(plan_payload: dict) -> MagicMock:
    """Build a mocked urllib response carrying an OpenAI choices payload."""
    body = {"choices": [{"message": {"content": json.dumps(plan_payload)}}]}
    mock_resp = MagicMock()
    mock_resp.read.return_value = json.dumps(body).encode("utf-8")
    mock_resp.__enter__.return_value = mock_resp
    return mock_resp


class TestThorLLME2E(unittest.TestCase):
    """Contract tests for local Thor OpenAI-compatible endpoint and fallback."""

    def setUp(self) -> None:
        self.planner = LLMPlanner(
            endpoint=THOR_ENDPOINT,
            model=THOR_MODEL,
            api_key="thor-local-key",
            timeout_s=2.0,
        )

    def test_thor_openai_request_contract(self) -> None:
        valid_plan = {
            "mission_name": "thor-perimeter",
            "drone_count": 4,
            "formation": "grid",
            "waypoints": [{"x": 50.0, "y": 75.0, "z": 35.0}],
        }
        mock_resp = _mock_openai_response(valid_plan)
        opener = MagicMock()
        opener.open.return_value = mock_resp
        planner = LLMPlanner(endpoint=THOR_HTTPS_ENDPOINT, model=THOR_MODEL, api_key="thor-local-key", timeout_s=2.0)
        with patch("swarm_net.llm_planner.urlrequest.build_opener", return_value=opener):
            planner.plan("Deploy 4 drones in grid")
        req = opener.open.call_args.args[0]
        self.assertEqual(req.full_url, THOR_HTTPS_ENDPOINT)
        self.assertEqual(req.get_header("Authorization"), "Bearer thor-local-key")
        sent = json.loads(req.data.decode("utf-8"))
        self.assertEqual(sent["model"], THOR_MODEL)
        self.assertFalse(sent["stream"])
        self.assertEqual(sent["messages"], [{"role": "user", "content": "Deploy 4 drones in grid"}])

    def test_thor_openai_response_parsing(self) -> None:
        valid_plan = {
            "mission_name": "thor-v-sweep",
            "drone_count": 6,
            "formation": "v_formation",
            "waypoints": [
                {"task_id": "alpha", "x": 120.0, "y": -40.0, "z": 60.0, "priority": 2},
                {"task_id": "bravo", "x": 240.0, "y": 80.0, "z": 75.0, "priority": 4},
            ],
        }
        mock_resp = _mock_openai_response(valid_plan)
        opener = MagicMock()
        opener.open.return_value = mock_resp
        planner = LLMPlanner(endpoint=THOR_HTTPS_ENDPOINT, model=THOR_MODEL, api_key="thor-local-key", timeout_s=2.0)
        with patch("swarm_net.llm_planner.urlrequest.build_opener", return_value=opener):
            plan = planner.plan("Sweep sector in v formation")
        self.assertEqual(plan.mission_name, "thor-v-sweep")
        self.assertEqual(plan.drone_count, 6)
        self.assertEqual(plan.formation, "v_formation")
        self.assertEqual(len(plan.waypoints), 2)
        self.assertEqual(plan.waypoints[0].task_id, "alpha")
        self.assertEqual(plan.waypoints[1].priority, 4)

    def test_thor_offline_fallback_on_errors(self) -> None:
        prompt = "Deploy 8 drones in circle at 40m to (150, -90)"
        for exc in (urlerror.URLError("thor unreachable"), TimeoutError("timed out")):
            with patch("swarm_net.llm_planner.urlrequest.urlopen", side_effect=exc):
                plan = self.planner.plan(prompt)
            self.assertEqual(plan.mission_name, "offline-mission")
            self.assertEqual(plan.drone_count, 8)
            self.assertEqual(plan.formation, "circle")
            self.assertEqual((plan.waypoints[0].x, plan.waypoints[0].y, plan.waypoints[0].z), (150.0, -90.0, 40.0))

        bad_resp = MagicMock()
        bad_resp.read.return_value = b'{"choices": [{"message": {"content": "not-json"}}]}'
        bad_resp.__enter__.return_value = bad_resp
        with patch("swarm_net.llm_planner.urlrequest.urlopen", return_value=bad_resp):
            fallback = self.planner.plan(prompt)
        self.assertEqual(fallback.mission_name, "offline-mission")
        self.assertEqual(fallback.drone_count, 8)


if __name__ == "__main__":
    unittest.main()
