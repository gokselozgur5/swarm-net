"""Unit tests for stdlib REST API server."""

import json
import threading
import unittest
from urllib import error as urlerror, request as urlrequest

from swarm_net.api_server import SwarmAPIState, create_server
from swarm_net.models import DroneState, Task, Vec3
from swarm_net.sim import SwarmSimulation


class TestAPIServer(unittest.TestCase):
    """Tests for SwarmRequestHandler endpoints."""

    def setUp(self) -> None:
        sim = SwarmSimulation(
            drones={"d1": DroneState("d1", Vec3(0.0, 0.0, 10.0))},
            tasks={"t1": Task("t1", Vec3(5.0, 0.0, 10.0))},
        )
        self.server = create_server(api_state=SwarmAPIState(sim=sim))
        self.port = self.server.server_address[1]
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def tearDown(self) -> None:
        self.server.shutdown()
        self.server.server_close()

    def _req(self, method: str, path: str, body: dict | None = None) -> tuple[int, dict]:
        data = json.dumps(body).encode("utf-8") if body is not None else None
        headers = {"Content-Type": "application/json"} if body is not None else {}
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
