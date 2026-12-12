"""Concurrent serve, pre-auth body reads, and vision history past the cap."""

import io
import json
import threading
import unittest
from urllib import request as urlrequest

from swarm_net.api_server import SwarmAPIState, SwarmRequestHandler, create_server
from swarm_net.service_auth import MAX_VISION_DETECTIONS, authorization_header

_TOKEN = "test-api-token"


class _Plan:
    def to_dict(self) -> dict:
        return {"waypoints": []}


class _BlockingPlanner:
    def __init__(self) -> None:
        self.entered = threading.Event()
        self.release = threading.Event()

    def plan(self, prompt: str, schema_hint: str = "") -> _Plan:
        self.entered.set()
        self.release.wait(timeout=3)
        return _Plan()


class _Reader:
    def __init__(self, payload: bytes) -> None:
        self._buf, self.calls = io.BytesIO(payload), 0

    def read(self, n: int) -> bytes:
        self.calls += 1
        return self._buf.read(n)


def _bare(path: str, reader: _Reader) -> SwarmRequestHandler:
    post = SwarmRequestHandler.__new__(SwarmRequestHandler)
    post.api_state = SwarmAPIState()
    post.api_token = _TOKEN
    post.path = path
    post.headers = {"Content-Length": "2"}
    post.rfile = reader
    post.wfile = io.BytesIO()
    post.send_response = lambda code, message=None: setattr(post, "status", code)
    post.send_header = lambda *_a: None
    post.end_headers = lambda: None
    return post


class TestVisionDetectGuards(unittest.TestCase):
    def test_unauthenticated_unknown_post_does_not_read_body(self) -> None:
        reader = _Reader(b"{}")
        post = _bare("/no-such-route", reader)
        SwarmRequestHandler.do_POST(post)
        self.assertEqual(post.status, 401)
        self.assertEqual(reader.calls, 0)

    def test_state_answers_during_slow_plan(self) -> None:
        planner = _BlockingPlanner()
        server = create_server(api_state=SwarmAPIState(planner=planner), api_token=_TOKEN)
        port = server.server_address[1]
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(planner.release.set)
        self.addCleanup(server.shutdown)
        self.addCleanup(server.server_close)

        def plan() -> None:
            payload = json.dumps({"prompt": "hold"}).encode()
            headers = {"Content-Type": "application/json", **authorization_header(_TOKEN)}
            req = urlrequest.Request(
                f"http://127.0.0.1:{port}/mission/plan", data=payload, headers=headers, method="POST"
            )
            urlrequest.urlopen(req, timeout=3).read()

        worker = threading.Thread(target=plan, daemon=True)
        worker.start()
        self.assertTrue(planner.entered.wait(2))
        req = urlrequest.Request(
            f"http://127.0.0.1:{port}/swarm/state", headers=authorization_header(_TOKEN)
        )
        with urlrequest.urlopen(req, timeout=1) as resp:
            self.assertEqual(resp.status, 200)
        planner.release.set()
        worker.join(timeout=2)
        self.assertFalse(worker.is_alive())

    def test_detect_accepts_past_history_limit(self) -> None:
        state = SwarmAPIState(detection_history_limit=2)
        state.detections_total = MAX_VISION_DETECTIONS
        server = create_server(api_state=state, api_token=_TOKEN)
        port = server.server_address[1]
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.shutdown)
        self.addCleanup(server.server_close)
        payload = json.dumps({"label": "late", "confidence": 0.2}).encode()
        headers = {"Content-Type": "application/json", **authorization_header(_TOKEN)}
        req = urlrequest.Request(
            f"http://127.0.0.1:{port}/vision/detect", data=payload, headers=headers, method="POST"
        )
        with urlrequest.urlopen(req, timeout=2) as resp:
            body = json.loads(resp.read().decode())
        self.assertEqual(body["total"], MAX_VISION_DETECTIONS + 1)
        self.assertLessEqual(len(state.detections), state.detection_history_limit)
