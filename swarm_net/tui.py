"""Interactive Thor LLM Mission TUI driving live Foxglove Studio 3D."""

from __future__ import annotations

import argparse
import asyncio
import logging
import os
import re
import readline  # noqa: F401 - enables arrow-key history in input()
import threading
from dataclasses import replace
from typing import Any

from swarm_net.foxglove_live_server import (
    _scene_payload,
    _tf_payload,
    apply_mission_plan,
    build_foxglove_server,
    build_mission_state,
)
from swarm_net.service_auth import DEFAULT_FOXGLOVE_PORT, DEFAULT_LOOPBACK_HOST
from swarm_net.llm_planner import LLMPlanner

DEFAULT_ENDPOINT: str | None = None
DEFAULT_MODEL = "qwen3-coder:30b"
_SCHEMA_HINT = (
    'Return ONLY valid JSON (no markdown, no backticks) matching: '
    '{"mission_name": str, "drone_count": int, "formation": "grid"|"v_formation"|"circle"|"line", '
    '"waypoints": [{"task_id": str, "x": float, "y": float, "z": float, "priority": int}]}. '
    "Use (0, 0, 1.5) for home/return commands. Mission: "
)
_HOME_INTENT_RE = re.compile(r"\b(?:home|return|rtb|eve)\b")
_HOME_TARGET = (0.0, 0.0, 1.5)


def apply_prompt_to_state(planner: LLMPlanner, prompt: str, state: dict[str, Any]) -> dict[str, Any]:
    """Query Thor LLMPlanner and update shared Foxglove mission state in place."""
    plan = planner.plan(prompt, schema_hint=_SCHEMA_HINT)
    lower_p = prompt.lower()
    is_home = bool(_HOME_INTENT_RE.search(lower_p))
    formation = "line" if "line" in lower_p else ("circle" if "circle" in lower_p or "orbit" in lower_p else plan.formation)
    if is_home:
        tx, ty, tz = _HOME_TARGET
    else:
        if not plan.waypoints:
            raise ValueError("plan returned no waypoints")
        wp = plan.waypoints[0]
        tx, ty, tz = wp.x, wp.y, wp.z
        applied = plan if formation == plan.formation else replace(plan, formation=formation)
        apply_mission_plan(state, applied)
    lock = state.setdefault("lock", threading.Lock())
    with lock:
        state["goal"] = "return" if is_home else plan.mission_name
        state["formation"] = formation
        state["target_x"] = tx
        state["target_y"] = ty
        state["target_z"] = tz
        if is_home and state.get("sim") is not None:
            from swarm_net.models import Task, Vec3
            sim = state["sim"]
            for drone in sim.drones.values():
                (drone.drone_id, drone.position.x, drone.position.y, drone.position.z)
            sim.tasks["active"] = Task(task_id="active", target=Vec3(tx, ty, tz))
    return {"mission": plan.mission_name, "formation": formation, "target": (tx, ty, tz)}


async def _wait_until_listening(server: Any) -> None:
    """Block until the listener owns the port, or raise the bind error."""
    wait_opened = getattr(server, "wait_opened", None)
    task = getattr(server, "_task", None)
    if wait_opened is None or task is None:
        return
    opened = asyncio.create_task(wait_opened())
    done, _pending = await asyncio.wait({opened, task}, return_when=asyncio.FIRST_COMPLETED)
    if task in done and not opened.done():
        opened.cancel()
        exc = task.exception()
        if exc is not None:
            raise exc
        raise RuntimeError("preview listener stopped before it bound")
    await opened


async def _serve_ws(
    state: dict[str, Any],
    host: str = DEFAULT_LOOPBACK_HOST,
    port: int = DEFAULT_FOXGLOVE_PORT,
    token: str | None = None,
    ready: threading.Event | None = None,
) -> None:
    async with build_foxglove_server(host, port, "swarm-net-tui", token) as server:
        await _wait_until_listening(server)
        if ready is not None:
            ready.set()
        tf_id = await server.add_channel({"topic": "/tf", "encoding": "json", "schemaName": "foxglove.FrameTransforms", "schema": '{"type":"object"}'})
        sc_id = await server.add_channel({"topic": "/swarm/scene", "encoding": "json", "schemaName": "foxglove.SceneUpdate", "schema": '{"type":"object"}'})
        t = 0.0
        while True:
            await server.send_message(tf_id, int(t * 1e9), _tf_payload())
            await server.send_message(sc_id, int(t * 1e9), _scene_payload(t, state))
            await asyncio.sleep(0.1)
            t += 0.1


def _own_preview(state, host, port, ready, failed, stop, errors) -> None:
    """Run the preview until stop and record a startup failure."""

    async def _run() -> None:
        task = asyncio.create_task(_serve_ws(state, host, port, ready=ready))
        while not stop.is_set() and not task.done():
            await asyncio.sleep(0.02)
        if not task.done():
            task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            return
        except Exception as exc:
            if not ready.is_set():
                errors.append(exc)

    try:
        asyncio.run(_run())
    finally:
        if not ready.is_set():
            failed.set()


def resolve_endpoint(endpoint: str | None = None) -> str | None:
    """Resolve LLM endpoint from explicit argument, SWARM_LLM_ENDPOINT env, or offline default."""
    if endpoint is not None:
        return endpoint
    return os.environ.get("SWARM_LLM_ENDPOINT") or DEFAULT_ENDPOINT


def require_viewer_extra() -> None:
    """Fail clearly when the Foxglove viewer extra is not installed."""
    try:
        import foxglove_websocket  # noqa: F401
    except ImportError as exc:
        raise RuntimeError(
            "swarm-net viewer extra is not installed; "
            "install it with: pip install 'swarm-net[viewer]'"
        ) from exc


def run_tui(
    endpoint: str | None = DEFAULT_ENDPOINT,
    model: str = DEFAULT_MODEL,
    host: str = DEFAULT_LOOPBACK_HOST,
) -> None:
    """Start Foxglove WS server in background and read mission commands from stdin."""
    require_viewer_extra()
    fox_log = logging.getLogger("FoxgloveServer")
    prior_disable = logging.root.manager.disable
    prior_level = fox_log.level
    fox_log.setLevel(max(prior_level, logging.WARNING))
    worker, stop = None, threading.Event()
    try:
        state = build_mission_state("patrol")
        planner = LLMPlanner(endpoint=resolve_endpoint(endpoint), model=model, timeout_s=60.0)
        preview = f"ws://{host}:{DEFAULT_FOXGLOVE_PORT}"
        ready, failed = threading.Event(), threading.Event()
        errors: list[BaseException] = []
        worker = threading.Thread(
            target=_own_preview,
            args=(state, host, DEFAULT_FOXGLOVE_PORT, ready, failed, stop, errors),
            daemon=True,
        )
        worker.start()
        while not ready.wait(0.02) and not failed.is_set():
            pass
        if not ready.is_set():
            raise errors[0] if errors else RuntimeError("preview failed")
        print(f"SWARM-NET TUI | Foxglove WS: {preview} | Type 'quit' to exit")
        while True:
            try:
                cmd = input("swarm-tui> ").strip()
            except (EOFError, KeyboardInterrupt):
                break
            if not cmd:
                continue
            if cmd.lower() in {"quit", "exit", "q"}:
                break
            print("Plan:", apply_prompt_to_state(planner, cmd, state))
    finally:
        stop.set()
        if worker is not None:
            worker.join(timeout=3)
        fox_log.setLevel(prior_level)
        logging.disable(prior_disable)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Interactive Swarm-Net Mission TUI")
    parser.add_argument("--endpoint", default=None, help="LLM endpoint URL (or set SWARM_LLM_ENDPOINT)")
    parser.add_argument("--model", default=DEFAULT_MODEL, help="LLM model name")
    parser.add_argument("--host", default=DEFAULT_LOOPBACK_HOST, help="Preview bind address; loopback unless set")
    args = parser.parse_args()
    run_tui(endpoint=args.endpoint, model=args.model, host=args.host)
