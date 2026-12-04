"""Unit tests for swarm_net.tui offline-safe endpoint defaults."""

from __future__ import annotations

from swarm_net import tui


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
