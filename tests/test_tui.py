"""Unit tests for swarm_net.tui offline-safe endpoint defaults."""

from __future__ import annotations

import asyncio
import logging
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
    monkeypatch.setattr(tui, "require_viewer_extra", lambda: None)
    monkeypatch.setattr(tui, "build_foxglove_server", lambda *_a, **_k: object())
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
