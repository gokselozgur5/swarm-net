"""Live Foxglove WebSocket server (foxglove.websocket.v1) streaming 8-drone SceneUpdate."""

import asyncio
import json
import math
import time
from typing import Any

from swarm_net.service_auth import DEFAULT_FOXGLOVE_PORT, DEFAULT_LOOPBACK_HOST, foxglove_server_kwargs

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


def _clamp_step(
    cur: tuple[float, float, float], tgt: tuple[float, float, float], max_step: float
) -> tuple[float, float, float]:
    dx, dy, dz = tgt[0] - cur[0], tgt[1] - cur[1], tgt[2] - cur[2]
    dist = math.sqrt(dx * dx + dy * dy + dz * dz)
    if dist <= max_step or dist == 0.0:
        return tgt
    scale = max_step / dist
    return (cur[0] + dx * scale, cur[1] + dy * scale, cur[2] + dz * scale)


def _scene_payload(t: float, mission_state: dict[str, Any] | None = None) -> bytes:
    ts = _timestamp()
    jammed_ids = set(mission_state.get("jammed_ids", (2, 4))) if mission_state else {2, 4}
    locked_ids = set(mission_state.get("locked_ids", (1, 3))) if mission_state else {1, 3}
    if mission_state and mission_state.get("sim") is not None:
        sim = mission_state["sim"]
        sim.step(0.1)
        entities = []
        for idx, drone in enumerate(sim.drones.values()):
            jammed = idx in jammed_ids and (10 <= int(t) % 30 < 20)
            color = {"r": 1.0, "g": 0.2, "b": 0.2, "a": 1.0} if jammed else {"r": 0.1, "g": 0.9, "b": 0.4, "a": 1.0}
            entities.append({
                "timestamp": ts, "frame_id": "map", "id": drone.drone_id,
                "lifetime": {"sec": 1, "nsec": 0}, "frame_locked": True,
                "cubes": [{"pose": {"position": {"x": drone.position.x, "y": drone.position.y, "z": drone.position.z},
                                    "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}},
                           "size": {"x": 0.6, "y": 0.6, "z": 0.25}, "color": color}],
            })
        return json.dumps({"deletions": [], "entities": entities}).encode("utf-8")
    tx = float(mission_state.get("target_x", 0.0)) if mission_state else 0.0
    ty = float(mission_state.get("target_y", 0.0)) if mission_state else 0.0
    tz = float(mission_state.get("target_z", 4.0)) if mission_state else 4.0
    formation = str(mission_state.get("formation", "circle")) if mission_state else "circle"
    home_mode = bool(mission_state and mission_state.get("goal", "").lower().startswith("return"))
    home_progress = min(1.0, t / 8.0) if home_mode else 0.0
    positions = mission_state.setdefault("_positions", {}) if mission_state is not None else None
    last_t = mission_state.get("_last_t") if mission_state is not None else None
    dt = max(0.0, t - last_t) if last_t is not None else 0.1
    max_step = (float(mission_state.get("max_speed", 5.0)) if mission_state else 5.0) * dt
    entities = []
    for i in range(8):
        angle = t * 0.4 + i * (math.pi / 4.0)
        jammed = (not home_mode) and (i in jammed_ids) and (10 <= int(t) % 30 < 20)
        locked = (not home_mode) and (i in locked_ids) and (int(t) % 30 >= 20)
        r = (6.0 * (1.0 - home_progress) + 1.2 * home_progress) if home_mode else (3.0 if locked else (6.0 + math.sin(t * 0.5 + i)))
        z = (4.0 * (1.0 - home_progress) + 1.5 * home_progress) if home_mode else (2.0 if jammed else tz + 0.5 * math.sin(t + i))
        px = (tx - i * 1.4 + math.sin(t * 0.5) * 0.3) if formation == "line" else (tx + r * math.cos(angle))
        py = (ty - i * 1.0) if formation == "line" else (ty + r * math.sin(angle))
        if positions is not None:
            if i in positions:
                px, py, z = _clamp_step(positions[i], (px, py, z), max_step)
            positions[i] = (px, py, z)
        color = {"r": 1.0, "g": 0.2, "b": 0.2, "a": 1.0} if jammed else ({"r": 1.0, "g": 0.85, "b": 0.1, "a": 1.0} if locked else {"r": 0.1, "g": 0.9, "b": 0.4, "a": 1.0})
        entities.append({
            "timestamp": ts, "frame_id": "map", "id": f"drone-{i + 1}",
            "lifetime": {"sec": 1, "nsec": 0}, "frame_locked": True,
            "cubes": [{"pose": {"position": {"x": px, "y": py, "z": z},
                                "orientation": {"x": 0.0, "y": 0.0, "z": math.sin(angle / 2), "w": math.cos(angle / 2)}},
                       "size": {"x": 0.6, "y": 0.6, "z": 0.25}, "color": color}],
        })
    if mission_state is not None:
        mission_state["_last_t"] = t
    return json.dumps({"deletions": [], "entities": entities}).encode("utf-8")


def build_mission_state(goal: str = "patrol") -> dict[str, Any]:
    """Build mission state hook from thor / llm_planner and real SwarmSimulation."""
    state: dict[str, Any] = {"goal": goal, "planner": "thor", "jammed_ids": [2, 4], "locked_ids": [1, 3]}
    try:
        from swarm_net import llm_planner  # noqa: F401
        from swarm_net.models import DroneState, Task, Vec3
        from swarm_net.sim import SwarmSimulation
        drones = {f"drone-{i + 1}": DroneState(drone_id=f"drone-{i + 1}", position=Vec3(float(i), 0.0, 4.0)) for i in range(8)}
        tasks = {"patrol-1": Task(task_id="patrol-1", target=Vec3(0.0, 0.0, 4.0))}
        state["planner"] = "llm_planner"
        state["sim"] = SwarmSimulation(drones=drones, tasks=tasks)
    except Exception:
        pass
    return state


async def main(
    host: str = DEFAULT_LOOPBACK_HOST,
    port: int = DEFAULT_FOXGLOVE_PORT,
    token: str | None = None,
) -> None:
    from foxglove_websocket.server import FoxgloveServer
    from foxglove_websocket.types import ChannelId

    mission_state = build_mission_state()
    ws_kwargs = foxglove_server_kwargs(token)
    async with FoxgloveServer(host, port, "swarm-net", **ws_kwargs) as server:
        chan_id: ChannelId = await server.add_channel({
            "topic": "/swarm/scene", "encoding": "json",
            "schemaName": "foxglove.SceneUpdate", "schema": SCENE_SCHEMA, "schemaEncoding": "jsonschema",
        })
        tf_id: ChannelId = await server.add_channel({
            "topic": "/tf", "encoding": "json",
            "schemaName": "foxglove.FrameTransforms", "schema": TF_SCHEMA, "schemaEncoding": "jsonschema",
        })
        print(f"Foxglove WebSocket listening on ws://{host}:{port}", flush=True)
        t0 = time.monotonic()
        while True:
            t = time.monotonic() - t0
            await server.send_message(tf_id, time.time_ns(), _tf_payload())
            await server.send_message(chan_id, time.time_ns(), _scene_payload(t, mission_state))
            await asyncio.sleep(0.1)


if __name__ == "__main__":
    asyncio.run(main())
