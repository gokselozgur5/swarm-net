"""Natural language to validated MissionPlan JSON schema planner."""

from dataclasses import dataclass, field
import json
import math
import re
from typing import Any, Optional
from urllib import error as urlerror, request as urlrequest
from urllib.parse import urljoin, urlsplit

MAX_DRONES = 100
MAX_ALTITUDE_M = 500.0
MAX_COORD_M = 10000.0
MAX_LLM_RESPONSE_BYTES = 65536
VALID_FORMATIONS = frozenset({"grid", "line", "circle", "v_formation"})


@dataclass(frozen=True)
class WaypointPlan:
    """Validated mission waypoint target."""

    task_id: str
    x: float
    y: float
    z: float
    priority: int = 1


@dataclass(frozen=True)
class MissionPlan:
    """Validated swarm mission plan schema."""

    mission_name: str
    drone_count: int
    formation: str
    waypoints: tuple[WaypointPlan, ...] = field(default_factory=tuple)
    source: str = "validated"

    def to_dict(self) -> dict[str, Any]:
        """Serialize mission plan to JSON-compatible dictionary."""
        return {
            "mission_name": self.mission_name,
            "drone_count": self.drone_count,
            "formation": self.formation,
            "source": self.source,
            "waypoints": [
                {"task_id": w.task_id, "x": w.x, "y": w.y, "z": w.z, "priority": w.priority}
                for w in self.waypoints
            ],
        }


def _parse_int(value: Any, field_name: str) -> int:
    try:
        return int(value)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f"{field_name} must be an integer") from exc


def _parse_float(value: Any, field_name: str) -> float:
    try:
        return float(value)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f"{field_name} must be a number") from exc


def validate_mission_plan(payload: dict[str, Any]) -> MissionPlan:
    """Validate raw dictionary against strict MissionPlan bounds."""
    if not isinstance(payload, dict):
        raise ValueError("mission plan payload must be a JSON object")
    name = str(payload.get("mission_name", "")).strip()
    if not name:
        raise ValueError("mission_name must be non-empty")
    count = _parse_int(payload.get("drone_count", 0), "drone_count")
    if not 1 <= count <= MAX_DRONES:
        raise ValueError(f"drone_count must be between 1 and {MAX_DRONES}")
    formation = str(payload.get("formation", "")).strip().lower()
    if formation not in VALID_FORMATIONS:
        raise ValueError(f"formation must be one of {sorted(VALID_FORMATIONS)}")
    raw_wps = payload.get("waypoints")
    if not isinstance(raw_wps, list) or not raw_wps:
        raise ValueError("waypoints must be a non-empty list")
    waypoints: list[WaypointPlan] = []
    for idx, wp in enumerate(raw_wps):
        if not isinstance(wp, dict):
            raise ValueError(f"waypoint {idx} must be a JSON object")
        missing = [axis for axis in ("x", "y", "z") if axis not in wp]
        if missing:
            raise ValueError(f"waypoint {idx} missing required coordinates: {', '.join(missing)}")
        x = _parse_float(wp["x"], f"waypoint {idx} x")
        y = _parse_float(wp["y"], f"waypoint {idx} y")
        z = _parse_float(wp["z"], f"waypoint {idx} z")
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
            raise ValueError(f"waypoint {idx} coordinates must be finite")
        if abs(x) > MAX_COORD_M or abs(y) > MAX_COORD_M:
            raise ValueError(f"waypoint {idx} x/y exceeds {MAX_COORD_M}m")
        if not 0.0 <= z <= MAX_ALTITUDE_M:
            raise ValueError(f"waypoint {idx} z must be in [0, {MAX_ALTITUDE_M}]m")
        prio = _parse_int(wp.get("priority", 1), f"waypoint {idx} priority")
        if not 1 <= prio <= 5:
            raise ValueError(f"waypoint {idx} priority must be in [1, 5]")
        tid = str(wp.get("task_id") or f"wp-{idx + 1}")
        waypoints.append(WaypointPlan(task_id=tid, x=x, y=y, z=z, priority=prio))
    return MissionPlan(mission_name=name, drone_count=count, formation=formation, waypoints=tuple(waypoints))


def _is_loopback(url: str) -> bool:
    host = (urlsplit(url).hostname or "").lower().rstrip(".")
    return host in {"localhost", "127.0.0.1", "::1"}


def _origin(url: str) -> tuple[str, str]:
    parts = urlsplit(url)
    return parts.scheme.lower(), parts.netloc.lower()


class EndpointRejected(Exception):
    """Scheme or response-size rejection that must not become an offline plan."""


def _tag(plan: MissionPlan, source: str) -> MissionPlan:
    return MissionPlan(plan.mission_name, plan.drone_count, plan.formation, plan.waypoints, source)


class _SameOriginRedirect(urlrequest.HTTPRedirectHandler):
    """Fail closed when a redirect would leave the configured origin."""

    def __init__(self, origin: tuple[str, str]) -> None:
        self._origin = origin

    def redirect_request(self, req, fp, code, msg, headers, newurl):
        target = urljoin(req.full_url, newurl)
        if _origin(target) != self._origin:
            raise urlerror.HTTPError(target, code, "cross-origin redirect rejected", headers, fp)
        return super().redirect_request(req, fp, code, msg, headers, newurl)


def _offline_parse(prompt: str) -> MissionPlan:
    """Deterministic offline natural-language fallback parser."""
    text = prompt.lower()
    count_match = re.search(r"\b(\d+)\s+drones?\b", text)
    drone_count = min(max(int(count_match.group(1)), 1), MAX_DRONES) if count_match else 4
    formation = "grid"
    for candidate in sorted(VALID_FORMATIONS):
        if candidate.replace("_", " ") in text or candidate in text:
            formation = candidate
            break
    alt_match = re.search(r"\b(?:at|altitude)\s+(\d+(?:\.\d+)?)\s*m?\b", text)
    altitude = min(float(alt_match.group(1)), MAX_ALTITUDE_M) if alt_match else 30.0
    coords = re.findall(r"\((-?\d+(?:\.\d+)?)\s*,\s*(-?\d+(?:\.\d+)?)\)", text)
    waypoints = [
        {"task_id": f"wp-{i + 1}", "x": float(cx), "y": float(cy), "z": altitude, "priority": 1}
        for i, (cx, cy) in enumerate(coords)
    ] or [{"task_id": "wp-1", "x": 100.0, "y": 100.0, "z": altitude, "priority": 1}]
    return validate_mission_plan({
        "mission_name": "offline-mission",
        "drone_count": drone_count,
        "formation": formation,
        "waypoints": waypoints,
    })


class LLMPlanner:
    """Mission planner supporting OpenAI-compatible/Ollama HTTP with offline fallback."""

    def __init__(self, endpoint: Optional[str] = None, model: str = "qwen2.5:7b", api_key: Optional[str] = None, timeout_s: float = 5.0) -> None:
        self.endpoint = endpoint.rstrip("/") if endpoint else None
        self.model = model
        self.api_key = api_key
        self.timeout_s = timeout_s

    def plan(self, prompt: str, schema_hint: str = "") -> MissionPlan:
        """Convert natural language prompt into a validated MissionPlan."""
        if not prompt or not prompt.strip():
            raise ValueError("prompt must be non-empty")
        endpoint = self.endpoint
        if not endpoint:
            return _tag(_offline_parse(prompt), "offline")
        try:
            raw = self._query_backend(schema_hint + prompt, endpoint)
            return _tag(validate_mission_plan(raw), "backend")
        except EndpointRejected:
            raise
        except (
            urlerror.URLError,
            TimeoutError,
            json.JSONDecodeError,
            KeyError,
            ValueError,
            TypeError,
            AttributeError,
            IndexError,
            OverflowError,
        ):
            return _tag(_offline_parse(prompt), "fallback")

    def _query_backend(self, prompt: str, endpoint: str) -> dict[str, Any]:
        is_generate = endpoint.endswith("/api/generate")
        is_ollama = endpoint.endswith("/api/chat") or is_generate
        if is_generate:
            body: dict[str, Any] = {"model": self.model, "prompt": prompt, "stream": False}
        else:
            body = {"model": self.model, "messages": [{"role": "user", "content": prompt}], "stream": False}
        headers = {"Content-Type": "application/json"}
        scheme = urlsplit(endpoint).scheme.lower()
        if scheme not in {"http", "https"}:
            raise EndpointRejected(f"refusing endpoint scheme {scheme!r}")
        req = urlrequest.Request(endpoint, data=json.dumps(body).encode("utf-8"), headers=headers, method="POST")
        if self.api_key and not is_ollama:
            if scheme != "https" and not _is_loopback(endpoint):
                raise urlerror.URLError("refusing credential on a cleartext non-loopback endpoint")
            req.add_unredirected_header("Authorization", f"Bearer {self.api_key}")
        opener = urlrequest.build_opener(_SameOriginRedirect(_origin(endpoint)))
        with opener.open(req, timeout=self.timeout_s) as resp:
            raw_bytes = resp.read(MAX_LLM_RESPONSE_BYTES + 1)
        if len(raw_bytes) > MAX_LLM_RESPONSE_BYTES:
            raise EndpointRejected("llm response exceeds MAX_LLM_RESPONSE_BYTES")
        data = json.loads(raw_bytes.decode("utf-8"))
        if is_generate:
            content = data["response"]
        elif "message" in data:
            content = data["message"]["content"]
        else:
            content = data["choices"][0]["message"]["content"]
        return json.loads(content)
