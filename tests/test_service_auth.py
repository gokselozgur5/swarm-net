"""Shared listener credentials must be provisioned before bind."""

from unittest.mock import patch

import pytest

from swarm_net.api_server import create_server
from swarm_net.service_auth import TOKEN_ENV_VAR, resolve_service_token

EXPLICIT = "explicit-synthetic-token"
ENV = "env-synthetic-token"


def _env(monkeypatch, value):
    if value is None:
        monkeypatch.delenv(TOKEN_ENV_VAR, raising=False)
    else:
        monkeypatch.setenv(TOKEN_ENV_VAR, value)


@pytest.mark.parametrize(
    ("explicit", "env"),
    [("", ENV), ("   ", ENV), ("\t\n", ENV), (None, None), (None, ""), (None, "  "), (None, "\n")],
)
def test_blank_credential_is_rejected(monkeypatch, explicit, env):
    _env(monkeypatch, env)
    with pytest.raises(ValueError, match=TOKEN_ENV_VAR) as caught:
        resolve_service_token(explicit)
    text = str(caught.value)
    assert EXPLICIT not in text and ENV not in text


def test_valid_explicit_and_environment_values(monkeypatch):
    _env(monkeypatch, ENV)
    assert resolve_service_token(EXPLICIT) == EXPLICIT
    assert resolve_service_token(None) == ENV


def test_create_server_stops_before_bind(monkeypatch):
    _env(monkeypatch, None)

    def opened(*_args, **_kwargs):
        raise AssertionError("listener opened")

    with patch("swarm_net.api_server.HTTPServer", opened):
        with pytest.raises(ValueError, match=TOKEN_ENV_VAR):
            create_server()
