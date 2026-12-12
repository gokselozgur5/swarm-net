"""Unit tests for stdlib REST API server."""

import io
import json
import threading
import unittest
from urllib import error as urlerror, request as urlrequest

from swarm_net.api_server import SwarmAPIState, SwarmRequestHandler, create_server
from swarm_net.models import DroneState, Task, Vec3
from swarm_net.service_auth import MAX_VISION_DETECTIONS, authorization_header
from swarm_net.sim import SwarmSimulation

_TEST_TOKEN = "test-api-token"


class TestAPIServer(unittest.TestCase):
    """Tests for SwarmRequestHandler endpoints."""

    def setUp(self) -> None:
        sim = SwarmSimulation(
            drones={"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))},
            tasks={"t1": Task("t1", Vec3(5.0, 0.0, 10.0))},
        )
        self.server = create_server(api_state=SwarmAPIState(sim=sim), api_token=_TEST_TOKEN)
        self.port = self.server.server_address[1]
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def tearDown(self) -> None:
        self.server.shutdown()
        self.server.server_close()

    def _req(
        self,
        method: str,
        path: str,
        body: dict | None = None,
        *,
        token: str | None = _TEST_TOKEN,
    ) -> tuple[int, dict]:
        data = json.dumps(body).encode("utf-8") if body is not None else None
        headers: dict[str, str] = {}
        if body is not None:
            headers["Content-Type"] = "application/json"
        if token is not None:
            headers.update(authorization_header(token))
        req = urlrequest.Request(f"http://127.0.0.1:{self.port}{path}", data=data, headers=headers, method=method)
        try:
            with urlrequest.urlopen(req, timeout=2.0) as resp:
                return resp.status, json.loads(resp.read().decode("utf-8"))
        except urlerror.HTTPError as err:
            return err.code, json.loads(err.read().decode("utf-8"))

    def test_state_step_plan_and_detect(self) -> None:
        code, state = self._req("GET", "/swarm/state")
        self.assertEqual(code, 200)
        self.assertIn("d1", state["drones"])

        code, stepped = self._req("POST", "/swarm/step", {"dt": 1.0})
        self.assertEqual(code, 200)
        self.assertEqual(stepped["sim_time"], 1.0)

        code, plan = self._req("POST", "/mission/plan", {"prompt": "patrol grid with 3 drones"})
        self.assertEqual(code, 200)
        self.assertIn("waypoints", plan)

        code, det = self._req("POST", "/vision/detect", {"label": "person", "confidence": 0.9})
        self.assertEqual(code, 200)
        self.assertEqual(det["total"], 1)

        code, _ = self._req("GET", "/unknown")
        self.assertEqual(code, 404)

    def test_mutating_post_without_credential_is_rejected(self) -> None:
        _, before = self._req("GET", "/swarm/state")
        code, body = self._req("POST", "/swarm/step", {"dt": 1.0}, token=None)
        self.assertEqual(code, 401)
        self.assertIn("error", body)
        _, after = self._req("GET", "/swarm/state")
        self.assertEqual(before["sim_time"], after["sim_time"])

    def test_get_state_without_credential_is_rejected(self) -> None:
        code, body = self._req("GET", "/swarm/state", token=None)
        self.assertEqual(code, 401)
        self.assertIn("error", body)

    def test_detections_continue_past_documented_bound(self) -> None:
        for i in range(MAX_VISION_DETECTIONS):
            code, _ = self._req("POST", "/vision/detect", {"label": f"obj-{i}", "confidence": 0.5})
            self.assertEqual(code, 200)
        code, body = self._req("POST", "/vision/detect", {"label": "overflow", "confidence": 0.1})
        self.assertEqual(code, 200)
        self.assertEqual(body["total"], MAX_VISION_DETECTIONS + 1)
        _, state = self._req("GET", "/swarm/state")
        self.assertEqual(state["detections_count"], MAX_VISION_DETECTIONS + 1)

    def test_detection_history_is_bounded_and_total_is_lifetime(self) -> None:
        state = SwarmAPIState(detection_history_limit=2)
        self.assertEqual(state.get_state()["detections_count"], 0)
        server = create_server(api_state=state, api_token=_TEST_TOKEN)
        port = server.server_address[1]
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        self.addCleanup(server.shutdown)
        self.addCleanup(server.server_close)

        def submit(index: int) -> dict:
            payload = json.dumps({"label": "marker", "confidence": 0.4, "frame_id": index}).encode()
            headers = {"Content-Type": "application/json", **authorization_header(_TEST_TOKEN)}
            req = urlrequest.Request(
                f"http://127.0.0.1:{port}/vision/detect", data=payload, headers=headers, method="POST"
            )
            with urlrequest.urlopen(req, timeout=2.0) as resp:
                self.assertEqual(resp.status, 200)
                return json.loads(resp.read().decode("utf-8"))

        for index in range(1, 5):
            body = submit(index)
            self.assertEqual(body["total"], index)
            self.assertEqual(state.get_state()["detections_count"], index)
            self.assertLessEqual(len(state.detections), 2)
        self.assertEqual(len(state.detections), 2)
        self.assertEqual(state.get_state()["detections_count"], 4)


class _Reader:
    def __init__(self, payload: bytes) -> None:
        self._buf, self.calls = io.BytesIO(payload), 0

    def read(self, n: int) -> bytes:
        self.calls += 1
        return self._buf.read(n)


def _framed_post(length: str, payload: bytes, *, limit: int = 4) -> object:
    sim = SwarmSimulation(drones={"d1": DroneState("d1", Vec3(0.0, 0.0, 1.0))}, tasks={})
    post = SwarmRequestHandler.__new__(SwarmRequestHandler)
    post.api_state = SwarmAPIState(sim=sim)
    post.api_token = _TEST_TOKEN
    post.path = "/swarm/step"
    post.headers = {"Content-Length": length, **authorization_header(_TEST_TOKEN)}
    post.rfile = _Reader(payload)
    post.wfile = io.BytesIO()
    post.status = None
    post.json_body_limit = limit
    post.send_response = lambda code, message=None: setattr(post, "status", code)
    post.send_header = lambda *_a: None
    post.end_headers = lambda: None
    return post


class TestJsonRequestReader(unittest.TestCase):
    def test_exact_object_decodes(self) -> None:
        self.assertEqual(SwarmRequestHandler._read_json(_framed_post("2", b"{}")), {})

    def test_short_or_invalid_length_is_client_error(self) -> None:
        for length, payload in (("3", b"{}"), ("-1", b"")):
            post = _framed_post(length, payload)
            SwarmRequestHandler.do_POST(post)
            self.assertEqual(post.status, 400)
            self.assertEqual(post.api_state.sim.sim_time, 0.0)

    def test_one_byte_over_limit_is_too_large_before_read(self) -> None:
        post = _framed_post("5", b"{}")
        SwarmRequestHandler.do_POST(post)
        self.assertEqual(post.status, 413)
        self.assertEqual(post.rfile.calls, 0)
        self.assertEqual(post.api_state.sim.sim_time, 0.0)

    def test_invalid_step_duration_is_client_error(self) -> None:
        bad = (b'{"dt":null}', b'{"dt":-1}', b'{"dt":NaN}', b'{"dt":Infinity}', b'{"dt":true}')
        for payload in bad:
            post = _framed_post(str(len(payload)), payload, limit=64)
            SwarmRequestHandler.do_POST(post)
            self.assertEqual(post.status, 400)
            self.assertEqual(post.api_state.sim.sim_time, 0.0)
            self.assertIn("error", json.loads(post.wfile.getvalue().decode()))
        ok = b'{"dt":1.5}'
        post = _framed_post(str(len(ok)), ok, limit=64)
        SwarmRequestHandler.do_POST(post)
        self.assertEqual(post.status, 200)
        state = json.loads(post.wfile.getvalue().decode())
        json.dumps(state, allow_nan=False)
        self.assertEqual(state["sim_time"], 1.5)