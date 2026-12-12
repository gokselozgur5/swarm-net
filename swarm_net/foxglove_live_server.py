"""Live Foxglove WebSocket server (foxglove.websocket.v1) streaming 8-drone SceneUpdate."""

import argparse
import asyncio
import json
import math
import threading
import time
from http.server import ThreadingHTTPServer
from typing import Any

from swarm_net.api_server import JsonBodyHandler, PayloadTooLarge
from swarm_net.service_auth import (
    DEFAULT_FOXGLOVE_PORT, DEFAULT_LOOPBACK_HOST, credentials_valid,
    foxglove_server_kwargs, resolve_service_token,
)

_VEC3 = {"type": "object", "properties": {"x": {"type": "number"}, "y": {"type": "number"}, "z": {"type": "number"}}}
_QUAT = {"type": "object", "properties": {"x": {"type": "number"}, "y": {"type": "number"}, "z": {"type": "number"}, "w": {"type": "number"}}}
_TS = {"type": "object", "properties": {"sec": {"type": "integer"}, "nsec": {"type": "integer"}}}
_COLOR = {"type": "object", "properties": {"r": {"type": "number"}, "g": {"type": "number"}, "b": {"type": "number"}, "a": {"type": "number"}}}

SCENE_SCHEMA = json.dumps({
    "type": "object",
    "properties": {
        "deletions": {"type": "array", "items": {"type": "object"}},
        "entities": {
            "type": "array",
            "items": {
                "type": "object",
                "properties": {
                    "timestamp": _TS, "frame_id": {"type": "string"}, "id": {"type": "string"},
                    "lifetime": _TS, "frame_locked": {"type": "boolean"},
                    "cubes": {"type": "array", "items": {"type": "object", "properties": {
                        "pose": {"type": "object", "properties": {"position": _VEC3, "orientation": _QUAT}},
                        "size": _VEC3, "color": _COLOR,
                    }}},
                },
            },
        },
    },
})

TF_SCHEMA = json.dumps({
    "type": "object",
    "properties": {
        "transforms": {"type": "array", "items": {"type": "object", "properties": {
            "timestamp": _TS, "parent_frame_id": {"type": "string"}, "child_frame_id": {"type": "string"},
            "translation": _VEC3, "rotation": _QUAT,
        }}},
    },
})


def _timestamp() -> dict[str, int]:
    now = time.time()
    sec = int(now)
    return {"sec": sec, "nsec": int((now - sec) * 1e9)}


def _tf_payload() -> bytes:
    return json.dumps({
        "transforms": [{
            "timestamp": _timestamp(),
            "parent_frame_id": "world",
            "child_frame_id": "map",
            "translation": {"x": 0.0, "y": 0.0, "z": 0.0},
            "rotation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
        }]
    }).encode("utf-8")


_MAX_FRAME_DT = 0.2
_PROMPT_PORT = 8780


def formation_offsets(formation: str, count: int, spacing: float = 3.0) -> list[tuple[float, float]]:
    """Return planar offsets that keep `count` drones from sharing one point."""
    if formation == "line":
        origin = (count - 1) * spacing / 2.0
        return [(-origin + i * spacing, 0.0) for i in range(count)]
    if formation == "circle":
        return [
            (6.0 * math.cos(2.0 * math.pi * i / count), 6.0 * math.sin(2.0 * math.pi * i / count))
            for i in range(count)
        ]
    if formation == "v_formation":
        offsets: list[tuple[float, float]] = []
        for i in range(count):
            rank = (i + 1) // 2
            side = -1.0 if i % 2 == 0 else 1.0
            offsets.append((side * rank * spacing, -rank * spacing))
        return offsets
    cols = max(1, math.ceil(math.sqrt(count)))
    return [((i % cols) * spacing, (i // cols) * spacing) for i in range(count)]


def apply_mission_plan(state: dict[str, Any], plan: Any, *, reset: bool = False) -> None:
    """Replace the live simulation with drones and tasks from a validated plan."""
    from swarm_net.models import DroneState, Task, Vec3
    from swarm_net.sim import SwarmSimulation

    waypoints = tuple(plan.waypoints)
    if len({wp.task_id for wp in waypoints}) != len(waypoints) or (
        len(waypoints) not in (1, plan.drone_count) and plan.drone_count != 1
    ):
        raise ValueError("unsupported mission plan")
    multi = plan.drone_count == 1 and len(waypoints) > 1
    lock = state.setdefault("lock", threading.Lock())
    with lock:
        previous: dict[str, Vec3] = {}
        retained: dict[str, Any] = {}
        speed = 2.0
        mesh = None
        live = state.get("sim")
        if live is not None:
            speed = live.speed_mps
            mesh = live.mesh
            previous = {d.drone_id: d.position for d in live.drones.values()}
            retained = {d.drone_id: d for d in live.drones.values()}
    if previous:
        cx = sum(p.x for p in previous.values()) / len(previous)
        cy = sum(p.y for p in previous.values()) / len(previous)
        cz = sum(p.z for p in previous.values()) / len(previous)
    else:
        cx, cy, cz = 0.0, 0.0, 4.0
    offsets = formation_offsets(plan.formation, plan.drone_count)
    drones: dict[str, DroneState] = {}
    tasks: dict[str, Task] = {}
    for i, (ox, oy) in enumerate(offsets):
        wp = waypoints[i % len(waypoints)]
        drone_id = f"drone-{i + 1}"
        pos = previous.get(drone_id, Vec3(cx + ox, cy + oy, cz))
        drone = DroneState(drone_id=drone_id, position=pos)
        prior = retained.get(drone_id)
        if prior is not None and not reset:
            drone.battery, drone.alive = prior.battery, prior.alive
        drones[drone_id] = drone
        if multi:
            continue
        tasks[f"wp-{i + 1}"] = Task(
            task_id=f"wp-{i + 1}",
            target=Vec3(wp.x + ox, wp.y + oy, wp.z),
            priority=wp.priority,
        )
    if multi:
        ox, oy = offsets[0]
        for wp in waypoints:
            tasks[wp.task_id] = Task(
                task_id=wp.task_id,
                target=Vec3(wp.x + ox, wp.y + oy, wp.z),
                priority=wp.priority,
            )
    with lock:
        state["goal"] = plan.mission_name
        state["formation"] = plan.formation
        state["_last_t"] = None
        sim = SwarmSimulation(drones=drones, tasks=tasks, speed_mps=speed, mesh=mesh)
        first = waypoints[0].task_id if multi else None
        sim.mesh.pending_mission = {
            f"drone-{i + 1}": tasks[first or f"wp-{i + 1}"] for i in range(len(offsets))
        }
        state["sim"] = sim


def _scene_payload(t: float, mission_state: dict[str, Any] | None = None) -> bytes:
    """Publish one Foxglove frame from the simulation step. No scripted orbit."""
    if mission_state is None or mission_state.get("sim") is None:
        raise ValueError("scene requires a simulation")
    lock = mission_state.setdefault("lock", threading.Lock())
    with lock:
        sim = mission_state["sim"]
        last_t = mission_state.get("_last_t")
        dt = _MAX_FRAME_DT if last_t is None else min(_MAX_FRAME_DT, max(0.0, t - last_t))
        mission_state["_last_t"] = t
        if dt > 0.0:
            sim.step(dt)
        poses = [
            (drone.drone_id, drone.position.x, drone.position.y, drone.position.z)
            for drone in sim.drones.values()
        ]
    ts = _timestamp()
    entities = []
    for drone_id, x, y, z in poses:
        entities.append({
            "timestamp": ts, "frame_id": "map", "id": drone_id,
            "lifetime": {"sec": 1, "nsec": 0}, "frame_locked": True,
            "cubes": [{"pose": {"position": {"x": x, "y": y, "z": z},
                                "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}},
                       "size": {"x": 0.6, "y": 0.6, "z": 0.25},
                       "color": {"r": 0.1, "g": 0.9, "b": 0.4, "a": 1.0}}],
        })
    return json.dumps({"deletions": [], "entities": entities}).encode("utf-8")


def build_mission_state(goal: str = "patrol") -> dict[str, Any]:
    """Build mission state hook from thor / llm_planner and real SwarmSimulation."""
    state: dict[str, Any] = {
        "goal": goal, "planner": "thor", "jammed_ids": [2, 4], "locked_ids": [1, 3], "lock": threading.Lock(),
    }
    try:
        from swarm_net import llm_planner  # noqa: F401
        from swarm_net.models import DroneState, Task, Vec3
        from swarm_net.sim import SwarmSimulation
        drones = {f"drone-{i + 1}": DroneState(drone_id=f"drone-{i + 1}", position=Vec3(float(i) * 3.0, 0.0, 4.0)) for i in range(8)}
        tasks = {
            f"patrol-{i + 1}": Task(task_id=f"patrol-{i + 1}", target=Vec3(float(i) * 3.0, 40.0, 4.0))
            for i in range(8)
        }
        state["planner"] = "llm_planner"
        state["sim"] = SwarmSimulation(drones=drones, tasks=tasks, speed_mps=2.0)
    except Exception:
        pass
    return state


def _serve_prompts(state: dict[str, Any], token: str) -> None:
    """Accept a natural-language prompt and apply the validated plan to the sim."""
    from swarm_net.llm_planner import LLMPlanner

    planner = LLMPlanner()

    class Handler(JsonBodyHandler):
        def do_POST(self) -> None:
            if self.path != "/prompt":
                self.send_error(404)
                return
            if not credentials_valid(self.headers, token):
                self.send_error(401)
                return
            if self.headers.get_content_type() != "application/json":
                self.send_error(415)
                return
            try:
                body = self._read_json()
            except PayloadTooLarge:
                self.send_error(413)
                return
            except (ValueError, RecursionError):
                self.send_error(400)
                return
            if not isinstance(body, dict):
                self.send_error(400)
                return
            prompt = body.get("prompt")
            if not isinstance(prompt, str) or not prompt.strip():
                self.send_error(400)
                return
            prompt = prompt.strip()
            plan = planner.plan(prompt)
            try:
                apply_mission_plan(state, plan, reset=body.get("reset") is True)
            except ValueError:
                self.send_error(400)
                return
            data = json.dumps(plan.to_dict()).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def log_message(self, fmt: str, *args: Any) -> None:
            return

    ThreadingHTTPServer(("127.0.0.1", _PROMPT_PORT), Handler).serve_forever()


def build_foxglove_server(
    host: str,
    port: int | None,
    name: str,
    token: str | None = None,
):
    """Construct a Foxglove server. Options go through server_kwargs; no socket yet."""
    from foxglove_websocket.server import FoxgloveServer

    ws_kwargs = foxglove_server_kwargs(token)
    return FoxgloveServer(
        host,
        port,
        name,
        server_kwargs={
            "compression": ws_kwargs["compression"],
            "process_request": ws_kwargs["process_request"],
        },
    )


async def main(
    host: str = DEFAULT_LOOPBACK_HOST,
    port: int = DEFAULT_FOXGLOVE_PORT,
    token: str | None = None,
) -> None:
    from foxglove_websocket.types import ChannelId

    token = resolve_service_token(token)
    mission_state = build_mission_state()
    async with build_foxglove_server(host, port, "swarm-net", token) as server:
        bound = f"ws://{server.host}:{server.port}"
        print(f"Foxglove WebSocket listening on {bound}", flush=True)
        chan_id: ChannelId = await server.add_channel({
            "topic": "/swarm/scene", "encoding": "json",
            "schemaName": "foxglove.SceneUpdate", "schema": SCENE_SCHEMA, "schemaEncoding": "jsonschema",
        })
        tf_id: ChannelId = await server.add_channel({
            "topic": "/tf", "encoding": "json",
            "schemaName": "foxglove.FrameTransforms", "schema": TF_SCHEMA, "schemaEncoding": "jsonschema",
        })
        print(f"Prompt POST http://127.0.0.1:{_PROMPT_PORT}/prompt", flush=True)
        threading.Thread(target=_serve_prompts, args=(mission_state, token), daemon=True).start()
        t0 = time.monotonic()
        while True:
            t = time.monotonic() - t0
            await server.send_message(tf_id, time.time_ns(), _tf_payload())
            await server.send_message(chan_id, time.time_ns(), _scene_payload(t, mission_state))
            await asyncio.sleep(0.1)


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    """Select a preview bind address. The default is loopback."""
    parser = argparse.ArgumentParser(description="Live Foxglove preview")
    parser.add_argument("--host", default=DEFAULT_LOOPBACK_HOST, help="Bind address; loopback unless set")
    return parser.parse_args(argv)


if __name__ == "__main__":
    asyncio.run(main(host=parse_args().host))
