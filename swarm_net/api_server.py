"""Stdlib HTTP REST API server for swarm mission planning and control."""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import threading
from typing import Any

from swarm_net.llm_planner import LLMPlanner
from swarm_net.models import DroneState, Task, Vec3
from swarm_net.service_auth import MAX_VISION_DETECTIONS, credentials_valid, resolve_service_token
from swarm_net.sim import SwarmSimulation

# Documented maximum JSON request body, in bytes.
MAX_JSON_BODY_BYTES = 65536
# Accepted-connection timeout. A stalled client cannot pin a worker past this.
REQUEST_SOCKET_TIMEOUT_S = 5.0


def _finite_field(value: object, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite number")
    try:
        number = float(value)
    except OverflowError as exc:
        raise ValueError(f"{name} must be a finite number") from exc
    if not math.isfinite(number):
        raise ValueError(f"{name} must be a finite number")
    return number


class PayloadTooLarge(Exception):
    """Declared body size is above the configured maximum."""


class SwarmAPIState:
    """Holds active simulation, planner, and vision detections."""

    def __init__(
        self,
        sim: SwarmSimulation | None = None,
        planner: LLMPlanner | None = None,
        detection_history_limit: int = MAX_VISION_DETECTIONS,
    ) -> None:
        self.sim = sim or SwarmSimulation(drones={}, tasks={})
        self.planner = planner or LLMPlanner()
        self._lock = threading.RLock()
        # Retained vision records. Lifetime submissions are detections_total.
        self.detection_history_limit = detection_history_limit
        self.detections: list[dict[str, Any]] = []
        self.detections_total = 0

    def get_state(self) -> dict[str, Any]:
        """Return JSON-serializable snapshot of swarm state."""
        with self._lock:
            return self._snapshot()

    def _snapshot(self) -> dict[str, Any]:
        return {
            "sim_time": self.sim.sim_time,
            "drones": {
                did: {
                    "x": d.position.x,
                    "y": d.position.y,
                    "z": d.position.z,
                    "battery": d.battery,
                    "alive": d.alive,
                    "active_task_id": d.active_task_id,
                }
                for did, d in self.sim.drones.items()
            },
            "tasks": {
                tid: {"completed": t.completed, "priority": t.priority}
                for tid, t in self.sim.tasks.items()
            },
            "detections_count": self.detections_total,
        }

    def record_detection(self, detection: dict[str, Any]) -> int:
        """Append one detection, drop records past the history limit, return the lifetime total."""
        with self._lock:
            self.detections_total += 1
            self.detections.append(detection)
            overflow = len(self.detections) - self.detection_history_limit
            if overflow > 0:
                del self.detections[:overflow]
            return self.detections_total


class JsonBodyHandler(BaseHTTPRequestHandler):
    """Read a size-limited JSON object from an HTTP request."""

    def _body_limit(self) -> int:
        return int(getattr(self, "json_body_limit", MAX_JSON_BODY_BYTES))

    def _read_json(self) -> dict[str, Any]:
        declared = self.headers.get("Content-Length", "0")
        if not isinstance(declared, str) or not declared.isdecimal():
            raise ValueError("invalid content length")
        length = int(declared)
        if length > self._body_limit():
            raise PayloadTooLarge("payload too large")
        if length == 0:
            return {}
        raw = self.rfile.read(length)
        if len(raw) != length:
            raise ValueError("incomplete body")
        try:
            data = json.loads(raw.decode("utf-8"))
        except RecursionError as exc:
            raise ValueError("JSON nesting exceeds the decoder limit") from exc
        if not isinstance(data, dict):
            raise ValueError("JSON body must be an object")
        return data


class SwarmRequestHandler(JsonBodyHandler):
    """HTTP request handler for swarm REST endpoints."""

    api_state: SwarmAPIState
    api_token: str

    def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
        """Suppress default stderr request logging."""

    def _send_json(self, status: int, payload: dict[str, Any]) -> None:
        body = json.dumps(payload).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _require_auth(self) -> bool:
        if credentials_valid(self.headers, self.api_token):
            return True
        self._send_json(401, {"error": "unauthorized"})
        return False

    def do_GET(self) -> None:
        """Handle GET requests."""
        if self.path == "/swarm/state":
            if not self._require_auth():
                return
            self._send_json(200, self.api_state.get_state())
            return
        self._send_json(404, {"error": "not_found"})

    def do_POST(self) -> None:
        """Handle POST requests."""
        try:
            if not self._require_auth():
                return
            body = self._read_json()
            if self.path == "/mission/plan":
                prompt = str(body.get("prompt", "")).strip()
                if not prompt:
                    raise ValueError("prompt is required")
                plan = self.api_state.planner.plan(prompt)
                self._send_json(200, plan.to_dict())
            elif self.path == "/swarm/step":
                dt = _finite_field(body.get("dt", 1.0), "dt")
                with self.api_state._lock:
                    self.api_state.sim.step(dt=dt)
                    snapshot = self.api_state._snapshot()
                self._send_json(200, snapshot)
            elif self.path == "/vision/detect":
                label = str(body.get("label", "unknown"))
                conf = _finite_field(body.get("confidence", 0.0), "confidence")
                det = {"label": label, "confidence": conf, "frame_id": body.get("frame_id", 0)}
                total = self.api_state.record_detection(det)
                self._send_json(200, {"accepted": True, "total": total})
            else:
                self._send_json(404, {"error": "not_found"})
        except PayloadTooLarge as exc:
            self._send_json(413, {"error": str(exc)})
        except (ValueError, json.JSONDecodeError) as exc:
            self._send_json(400, {"error": str(exc)})


def create_server(
    host: str = "127.0.0.1",
    port: int = 0,
    api_state: SwarmAPIState | None = None,
    api_token: str | None = None,
) -> ThreadingHTTPServer:
    """Create a threaded HTTP server bound to host and port."""
    state = api_state or SwarmAPIState()
    token = resolve_service_token(api_token)

    class BoundHandler(SwarmRequestHandler):
        api_state = state
        api_token = token
        timeout = REQUEST_SOCKET_TIMEOUT_S

    server = ThreadingHTTPServer((host, port), BoundHandler)
    server.timeout = REQUEST_SOCKET_TIMEOUT_S
    server.daemon_threads = True
    return server
