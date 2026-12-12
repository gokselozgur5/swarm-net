"""Unit tests for LLM mission planner and bounds validation."""

import json
import unittest
from email.message import Message
from unittest.mock import MagicMock, patch
from urllib import error as urlerror, request as urlrequest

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
        opener = MagicMock()
        opener.open.return_value = mock_resp
        with patch("swarm_net.llm_planner.urlrequest.build_opener", return_value=opener):
            plan = planner.plan("recon mission")
        self.assertEqual(plan.mission_name, "recon")
        self.assertEqual(plan.formation, "line")
        opener.open.side_effect = urlerror.URLError("down")
        with patch("swarm_net.llm_planner.urlrequest.build_opener", return_value=opener):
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

    def test_credential_scoped_to_configured_https_origin(self) -> None:
        calls: list[tuple[str, str | None]] = []
        content = json.dumps({"mission_name": "secure", "drone_count": 1, "formation": "grid", "waypoints": [{"x": 1, "y": 2, "z": 3}]})
        body = json.dumps({"choices": [{"message": {"content": content}}]}).encode()
        redirect = {"on": False}
        class _Resp:
            def __init__(self, code: int, location: str | None = None) -> None:
                self.code, self.msg, self.headers = code, "OK", Message()
                if location:
                    self.headers["Location"] = location
            info = lambda self: self.headers
            read = lambda self, _n=-1: body
            close = lambda self: None
            __enter__ = lambda self: self
            def __exit__(self, *_a):
                return False
        class _Transport(urlrequest.BaseHandler):
            handler_order = 0
            def https_open(self, req):
                calls.append((req.full_url, req.get_header("Authorization")))
                if redirect["on"] and req.full_url.startswith("https://models.example/"):
                    return _Resp(302, "https://evil.example/steal")
                return _Resp(200)
            http_open = https_open
        real_build = urlrequest.build_opener

        def build(*handlers):
            return real_build(_Transport(), *handlers)

        def blocked(req, timeout=None):
            calls.append((req.full_url, req.get_header("Authorization")))
            raise urlerror.URLError("transport")

        secure = LLMPlanner(endpoint="https://models.example/v1/chat/completions", api_key="dummy-secret")
        with patch("swarm_net.llm_planner.urlrequest.urlopen", side_effect=blocked), patch("swarm_net.llm_planner.urlrequest.build_opener", side_effect=build):
            raw = secure._query_backend("ping", secure.endpoint)
            self.assertEqual((calls, raw["mission_name"]), ([("https://models.example/v1/chat/completions", "Bearer dummy-secret")], "secure"))
            calls.clear()
            plain = LLMPlanner(endpoint="http://models.example/v1/chat/completions", api_key="dummy-secret")
            with self.assertRaises(urlerror.URLError):
                plain._query_backend("ping", plain.endpoint)
            self.assertFalse(any(auth for _url, auth in calls))
            calls.clear()
            redirect["on"] = True
            with self.assertRaises(urlerror.HTTPError):
                secure._query_backend("ping", secure.endpoint)
            self.assertEqual([url for url, _auth in calls], ["https://models.example/v1/chat/completions"])

    def test_validate_and_plan_reject_nan_coordinates(self) -> None:
        base = {"mission_name": "m", "drone_count": 2, "formation": "grid"}
        for wp in (
            {"x": float("nan"), "y": 0.0, "z": 10.0},
            {"x": 0.0, "y": "nan", "z": 10.0},
            {"x": float("inf"), "y": 0.0, "z": 10.0},
            {"x": 0.0, "y": 0.0, "z": float("nan")},
        ):
            with self.assertRaises(ValueError):
                validate_mission_plan({**base, "waypoints": [wp]})

        nan_body = '{"mission_name":"m","drone_count":2,"formation":"grid","waypoints":[{"x":NaN,"y":NaN,"z":10}]}'
        payload = {"message": {"content": nan_body}}
        mock_resp = MagicMock()
        mock_resp.read.return_value = json.dumps(payload).encode("utf-8")
        mock_resp.__enter__.return_value = mock_resp
        planner = LLMPlanner(endpoint="http://127.0.0.1:11434/api/chat")
        opener = MagicMock()
        opener.open.return_value = mock_resp
        with patch("swarm_net.llm_planner.urlrequest.build_opener", return_value=opener):
            plan = planner.plan("Deploy 3 drones in line")
        self.assertEqual(plan.mission_name, "offline-mission")
        self.assertEqual(plan.drone_count, 3)

    def test_wrong_shaped_llm_replies_fall_back_to_offline(self) -> None:
        valid_wp = {"x": 0, "y": 0, "z": 10}
        base = {"mission_name": "m", "drone_count": 2, "formation": "grid", "waypoints": [valid_wp]}
        for bad_payload in (
            [1, 2, 3],
            None,
            {**base, "drone_count": None},
            {**base, "drone_count": float("inf")},
            {**base, "waypoints": ["wp-a"]},
            {**base, "waypoints": [{**valid_wp, "x": None}]},
            {**base, "waypoints": [{**valid_wp, "priority": None}]},
        ):
            with self.assertRaises(ValueError):
                validate_mission_plan(bad_payload)  # type: ignore[arg-type]

        replies = [
            {"choices": []},
            {"choices": [{"message": {"content": {"mission_name": "obj"}}}]},
            {"choices": [{"message": {"content": "[1,2,3]"}}]},
            {"choices": [{"message": {"content": "null"}}]},
            {"choices": [{"message": {"content": json.dumps({**base, "drone_count": None})}}]},
            {"choices": [{"message": {"content": '{"mission_name":"m","drone_count":1e999,"formation":"grid","waypoints":[{"x":0,"y":0,"z":10}]}'}}]},
            {"choices": [{"message": {"content": json.dumps({**base, "waypoints": ["wp-a"]})}}]},
            {"choices": [{"message": {"content": json.dumps({**base, "waypoints": [{**valid_wp, "x": None}]})}}]},
            {"choices": [{"message": {"content": json.dumps({**base, "waypoints": [{**valid_wp, "priority": None}]})}}]},
        ]
        planner = LLMPlanner(endpoint="http://127.0.0.1:8000/v1/chat/completions")
        for reply in replies:
            mock_resp = MagicMock()
            mock_resp.read.return_value = json.dumps(reply).encode("utf-8")
            mock_resp.__enter__.return_value = mock_resp
            opener = MagicMock()
            opener.open.return_value = mock_resp
            with patch("swarm_net.llm_planner.urlrequest.build_opener", return_value=opener):
                plan = planner.plan("Deploy 3 drones in line")
            self.assertEqual(plan.mission_name, "offline-mission")
            self.assertEqual(plan.drone_count, 3)

    def test_ollama_generate_endpoint_sends_prompt_and_reads_response(self) -> None:
        captured: list[dict[str, object]] = []
        plan_json = json.dumps({
            "mission_name": "recon-gen",
            "drone_count": 3,
            "formation": "line",
            "waypoints": [{"x": 10, "y": 20, "z": 50}],
        })
        mock_resp = MagicMock()
        mock_resp.read.return_value = json.dumps({"response": plan_json, "done": True}).encode("utf-8")
        mock_resp.__enter__.return_value = mock_resp

        def fake_open(req, timeout=None):
            captured.append(json.loads(req.data.decode("utf-8")))
            return mock_resp

        opener = MagicMock()
        opener.open.side_effect = fake_open
        planner = LLMPlanner(endpoint="http://127.0.0.1:11434/api/generate", model="qwen2.5:7b")
        with patch("swarm_net.llm_planner.urlrequest.build_opener", return_value=opener):
            plan = planner.plan("recon mission with 3 drones")
        self.assertEqual(captured, [{"model": "qwen2.5:7b", "prompt": "recon mission with 3 drones", "stream": False}])
        self.assertEqual(plan.mission_name, "recon-gen")
        self.assertEqual(plan.drone_count, 3)

    def test_file_scheme_is_rejected(self) -> None:
        planner = LLMPlanner(endpoint="file:///etc/passwd")
        with self.assertRaises(Exception) as ctx:
            planner.plan("Deploy 4 drones in grid")
        self.assertIn("scheme", str(ctx.exception).lower())

    def test_oversized_response_is_rejected(self) -> None:
        from swarm_net.llm_planner import MAX_LLM_RESPONSE_BYTES

        mock_resp = MagicMock()
        mock_resp.read.return_value = b"x" * (MAX_LLM_RESPONSE_BYTES + 1)
        mock_resp.__enter__.return_value = mock_resp
        opener = MagicMock()
        opener.open.return_value = mock_resp
        planner = LLMPlanner(endpoint="http://127.0.0.1:11434/api/chat")
        with patch("swarm_net.llm_planner.urlrequest.urlopen", return_value=mock_resp), patch(
            "swarm_net.llm_planner.urlrequest.build_opener", return_value=opener
        ):
            with self.assertRaises(Exception) as ctx:
                planner.plan("Deploy 4 drones in grid")
        self.assertIn("MAX_LLM_RESPONSE_BYTES", str(ctx.exception))

    def test_fallback_records_source(self) -> None:
        opener = MagicMock()
        opener.open.side_effect = urlerror.URLError("down")
        planner = LLMPlanner(endpoint="http://127.0.0.1:11434/api/chat")
        with patch("swarm_net.llm_planner.urlrequest.urlopen", side_effect=urlerror.URLError("down")), patch(
            "swarm_net.llm_planner.urlrequest.build_opener", return_value=opener
        ):
            plan = planner.plan("Deploy 4 drones in grid")
        self.assertEqual(plan.to_dict()["source"], "fallback")

    def test_validate_mission_plan_missing_waypoint_coords_raises_value_error(self) -> None:
        with self.assertRaisesRegex(ValueError, "missing"):
            validate_mission_plan({
                "mission_name": "m",
                "drone_count": 2,
                "formation": "grid",
                "waypoints": [{"x": 1, "y": 2}],
            })


if __name__ == "__main__":
    unittest.main()
