"""Unit tests for swarm_net.tui offline-safe endpoint defaults."""

from __future__ import annotations

import asyncio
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
