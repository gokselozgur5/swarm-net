"""Unit tests for swarm_net.tui offline-safe endpoint defaults."""

from __future__ import annotations

import asyncio
import logging
import threading
import time

from swarm_net import tui
from swarm_net.service_auth import DEFAULT_FOXGLOVE_PORT, DEFAULT_LOOPBACK_HOST


def test_default_endpoint_is_offline_safe() -> None:
    """Default TUI endpoint must be None so no hardcoded LAN IP is used."""
    assert tui.DEFAULT_ENDPOINT is None


def test_resolve_endpoint_prefers_explicit_then_env(monkeypatch) -> None:
    """Endpoint resolution prefers explicit arg, then SWARM_LLM_ENDPOINT, then None."""
    monkeypatch.delenv("SWARM_LLM_ENDPOINT", raising=False)
    assert tui.resolve_endpoint() is None

    monkeypatch.setenv("SWARM_LLM_ENDPOINT", "http://localhost:11434/v1/chat/completions")
    assert tui.resolve_endpoint() == "http://localhost:11434/v1/chat/completions"
    assert tui.resolve_endpoint("http://custom:8000/v1") == "http://custom:8000/v1"


def test_tui_preview_bind_matches_the_listener(monkeypatch, capsys) -> None:
    """Loopback is the default. An explicit host is kept and reported."""
    recorded: list[tuple[str, int]] = []

    class Listener:
        def __init__(self, host: str, port: int) -> None:
            self.host = host
            self.port = port

        async def __aenter__(self) -> "Listener":
            return self

        async def __aexit__(self, *_exc: object) -> bool:
            return False

        async def add_channel(self, *_args: object, **_kwargs: object) -> int:
            await asyncio.Event().wait()
            return 1

    def build(host: str, port: int, _name: str, token: str | None = None) -> Listener:
        recorded.append((host, port))
        return Listener(host, port)

    monkeypatch.setattr(tui, "require_viewer_extra", lambda: None)
    monkeypatch.setattr(tui, "build_foxglove_server", build)
    monkeypatch.setattr("builtins.input", lambda _prompt="": "quit")

    def check(host: str) -> None:
        recorded.clear()
        tui.run_tui(endpoint=None, host=host)
        for _ in range(200):
            if recorded:
                break
            time.sleep(0.01)
        assert recorded == [(host, DEFAULT_FOXGLOVE_PORT)]
        assert f"ws://{host}:{DEFAULT_FOXGLOVE_PORT}" in capsys.readouterr().out

    check(DEFAULT_LOOPBACK_HOST)
    check("10.2.0.8")


def test_run_tui_restores_logging_and_keeps_other_loggers(monkeypatch) -> None:
    """Quit and a startup error restore logging and still deliver unrelated logs."""
    fox = logging.getLogger("FoxgloveServer")
    other = logging.getLogger("swarm_net.tui_unrelated")
    saved = (logging.root.manager.disable, fox.level, other.level, other.propagate)
    delivered: list[str] = []
    handler = logging.Handler()
    handler.emit = lambda record: delivered.append(record.getMessage())  # type: ignore[method-assign]
    other.addHandler(handler)
    other.setLevel(logging.DEBUG)
    other.propagate = False
    logging.disable(15)
    class _Hold:
        async def __aenter__(self) -> "_Hold":
            return self

        async def __aexit__(self, *_exc: object) -> bool:
            return False

        async def add_channel(self, *_a: object, **_k: object) -> int:
            await asyncio.Event().wait()
            return 1

    monkeypatch.setattr(tui, "require_viewer_extra", lambda: None)
    monkeypatch.setattr(tui, "build_foxglove_server", lambda *_a, **_k: _Hold())
    before = (logging.root.manager.disable, fox.level)
    try:
        monkeypatch.setattr("builtins.input", lambda _p="": other.info("during-quit") or "quit")
        tui.run_tui(endpoint=None)
        assert (logging.root.manager.disable, fox.level) == before
        assert delivered == ["during-quit"]

        def fail_startup(_name: str) -> dict:
            other.info("during-startup-error")
            raise RuntimeError("startup")

        monkeypatch.setattr(tui, "build_mission_state", fail_startup)
        try:
            tui.run_tui(endpoint=None)
        except RuntimeError as exc:
            assert str(exc) == "startup"
        else:
            raise AssertionError("startup error was swallowed")
        assert (logging.root.manager.disable, fox.level) == before
        assert delivered == ["during-quit", "during-startup-error"]
    finally:
        other.removeHandler(handler)
        logging.disable(saved[0])
        fox.setLevel(saved[1])
        other.setLevel(saved[2])
        other.propagate = saved[3]


def test_preview_failure_is_visible_and_quit_stops_worker(monkeypatch, capsys) -> None:
    """A failed listener is not announced ready, and quit or EOF joins the worker."""
    live: list[object] = []

    class Preview:
        def __init__(self, fail: bool) -> None:
            self.fail, self.ready, self.stopped = fail, threading.Event(), threading.Event()

        async def __aenter__(self) -> "Preview":
            if self.fail:
                raise RuntimeError("listener down")
            live.append(self)
            self.ready.set()
            return self

        async def __aexit__(self, *_exc: object) -> bool:
            live.remove(self) if self in live else None
            self.stopped.set()
            return False

        async def add_channel(self, *_a: object, **_k: object) -> int:
            await asyncio.Event().wait()
            return 1

    monkeypatch.setattr(tui, "require_viewer_extra", lambda: None)
    monkeypatch.setattr("builtins.input", lambda _p="": "quit")
    monkeypatch.setattr(tui, "build_foxglove_server", lambda *_a, **_k: Preview(True))
    try:
        tui.run_tui(endpoint=None)
    except RuntimeError as exc:
        assert str(exc) == "listener down"
    else:
        raise AssertionError("startup failure was hidden")
    assert "Foxglove WS" not in capsys.readouterr().out
    opened: list[Preview] = []
    monkeypatch.setattr(tui, "build_foxglove_server", lambda *_a, **_k: opened.append(Preview(False)) or opened[-1])
    seen: list[bool] = []
    monkeypatch.setattr("builtins.input", lambda _p="": seen.append(opened[-1].ready.is_set()) or "quit")
    tui.run_tui(endpoint=None)
    assert seen == [True] and opened[0].stopped.is_set() and live == []
    assert "Foxglove WS" in capsys.readouterr().out

    def eof(_prompt: str = "") -> str:
        raise EOFError

    monkeypatch.setattr("builtins.input", eof)
    tui.run_tui(endpoint=None)
    assert opened[1].stopped.is_set() and live == []


def test_apply_prompt_offline_schema_hint_and_home_target(monkeypatch) -> None:
    """Offline parser receives bare prompt, home targets (0,0,1.5), and hint uses v_formation."""
    from swarm_net.foxglove_live_server import build_mission_state
    from swarm_net.llm_planner import LLMPlanner

    assert '"v_formation"' in tui._SCHEMA_HINT
    assert "v_wedge" not in tui._SCHEMA_HINT

    planner = LLMPlanner(endpoint=None)
    state = build_mission_state("patrol")

    res_home = tui.apply_prompt_to_state(planner, "return home", state)
    assert res_home["target"] == (0.0, 0.0, 1.5)
    assert state["goal"] == "return"
    active = state["sim"].tasks["active"].target
    assert (active.x, active.y, active.z) == (0.0, 0.0, 1.5)

    assert tui.apply_prompt_to_state(planner, "grid search with 4 drones", state)["formation"] == "grid"
    assert tui.apply_prompt_to_state(planner, "v formation sweep with 6 drones", state)["formation"] == "v_formation"

    res_every = tui.apply_prompt_to_state(planner, "survey every sector at 40 m", state)
    assert state["goal"] != "return"
    assert res_every["target"] != (0.0, 0.0, 1.5)

    seen_prompts: list[str] = []
    backend = LLMPlanner(endpoint="http://127.0.0.1:11434/v1/chat/completions")

    def fake_query(prompt: str, _ep: str) -> dict:
        seen_prompts.append(prompt)
        raise ValueError("simulated backend error")

    monkeypatch.setattr(backend, "_query_backend", fake_query)
    res_fb = tui.apply_prompt_to_state(backend, "grid search with 4 drones", state)
    assert seen_prompts == [tui._SCHEMA_HINT + "grid search with 4 drones"]
    assert res_fb["formation"] == "grid"


def test_apply_prompt_holds_lock_while_scene_reads() -> None:
    """Prompt updates and scene reads share the mission lock."""
    import threading

    from swarm_net.foxglove_live_server import _scene_payload, build_mission_state
    from swarm_net.llm_planner import LLMPlanner

    state = build_mission_state("patrol")
    lock = state["lock"]
    seen: list[bool] = []

    class Watching(dict):
        def __setitem__(self, key, value):
            seen.append(lock.locked())
            super().__setitem__(key, value)

        def values(self):
            seen.append(lock.locked())
            return super().values()

    state["sim"].drones = Watching(state["sim"].drones)
    state["sim"].tasks = Watching(state["sim"].tasks)
    tui.apply_prompt_to_state(LLMPlanner(endpoint=None), "return home", state)
    assert seen and all(seen)
    errors: list[BaseException] = []

    def prompt_loop() -> None:
        try:
            for _ in range(6):
                tui.apply_prompt_to_state(LLMPlanner(endpoint=None), "return home", state)
        except BaseException as exc:
            errors.append(exc)

    def scene_loop() -> None:
        try:
            for step in range(6):
                _scene_payload(float(step), state)
        except BaseException as exc:
            errors.append(exc)

    workers = [threading.Thread(target=prompt_loop), threading.Thread(target=scene_loop)]
    for worker in workers:
        worker.start()
    for worker in workers:
        worker.join(timeout=10)
    assert not any(worker.is_alive() for worker in workers)
    assert not errors


def test_prompt_mid_run_applies_two_drone_line() -> None:
    """A mid-run two-drone line replaces the eight patrols in the next frames."""
    import json

    from swarm_net.foxglove_live_server import _scene_payload, build_mission_state
    from swarm_net.llm_planner import LLMPlanner

    state = build_mission_state("patrol")
    for step in range(3):
        _scene_payload(step * 0.2, state)
    tui.apply_prompt_to_state(
        LLMPlanner(endpoint=None), "2 drones in line at 4m to (50,0)", state
    )
    frames = [
        json.loads(_scene_payload(1.0 + step * 0.2, state))["entities"] for step in range(3)
    ]
    assert [entity["id"] for entity in frames[0]] == ["drone-1", "drone-2"]
    assert all(len(frame) == 2 for frame in frames)
    owners = {task.assigned_to for task in state["sim"].tasks.values()}
    assert owners == {"drone-1", "drone-2"}
    assert all(task.task_id.startswith("wp-") for task in state["sim"].tasks.values())
    xs = [frame[0]["cubes"][0]["pose"]["position"]["x"] for frame in frames]
    assert xs[0] > 0.0 and xs[1] > xs[0] and xs[2] > xs[1]


def test_apply_prompt_to_state_empty_waypoints() -> None:
    """Home commands tolerate empty waypoints; non-home commands raise ValueError."""
    from types import SimpleNamespace
    import pytest

    class _EmptyPlanner:
        def plan(self, _prompt: str, schema_hint: str = "") -> SimpleNamespace:
            return SimpleNamespace(mission_name="empty", formation="grid", waypoints=[])

    state: dict = {"goal": "patrol", "formation": "grid", "target_x": 0.0, "target_y": 0.0, "target_z": 1.0}
    home_res = tui.apply_prompt_to_state(_EmptyPlanner(), "return home", state)
    assert home_res["target"] == (0.0, 0.0, 1.5)
    assert state["goal"] == "return"

    with pytest.raises(ValueError, match="no waypoints"):
        tui.apply_prompt_to_state(_EmptyPlanner(), "patrol sector", state)


def _bound_port():
    import socket

    held = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    held.bind((DEFAULT_LOOPBACK_HOST, 0))
    held.listen(1)
    host, port = held.getsockname()[:2]
    return held, host, port


def test_occupied_preview_port_is_not_ready() -> None:
    """Startup on an occupied port reports the bind error and leaves ready unset."""
    import errno

    from swarm_net.foxglove_live_server import build_mission_state

    held, host, port = _bound_port()
    ready = threading.Event()

    async def occupied() -> None:
        await tui._serve_ws(build_mission_state(), host, port, "preview-test", ready)

    try:
        caught: OSError | None = None
        try:
            asyncio.run(asyncio.wait_for(occupied(), timeout=2))
        except OSError as exc:
            caught = exc
        assert caught is not None and caught.errno == errno.EADDRINUSE
        assert not ready.is_set()
    finally:
        held.close()


def test_ready_preview_accepts_a_client() -> None:
    """A client can connect as soon as the preview reports ready."""
    import websockets
    from swarm_net.foxglove_live_server import build_mission_state

    held, host, port = _bound_port()
    held.close()
    ready = threading.Event()

    async def open_preview() -> None:
        task = asyncio.create_task(
            tui._serve_ws(build_mission_state(), host, port, "preview-test", ready)
        )
        try:
            while not ready.is_set():
                if task.done():
                    await task
                await asyncio.sleep(0.01)
            async with websockets.connect(
                f"ws://{host}:{port}/?token=preview-test",
                subprotocols=["foxglove.websocket.v1"],
                open_timeout=2,
            ):
                pass
        finally:
            task.cancel()
            try:
                await task
            except asyncio.CancelledError:
                pass

    asyncio.run(asyncio.wait_for(open_preview(), timeout=3))
