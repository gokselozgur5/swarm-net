"""Shared listener credentials must be provisioned before bind."""

import hmac
from unittest.mock import patch

import pytest

from swarm_net.api_server import create_server
from swarm_net.service_auth import TOKEN_ENV_VAR, credentials_valid, resolve_service_token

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


def test_service_credentials_use_digest_comparison():
    token = "synthetic-ü"
    with patch.object(hmac, "compare_digest", wraps=hmac.compare_digest) as compare:
        for supplied, expected in [(token, True), ("different", False)]:
            header = f"Bearer {supplied}"
            assert credentials_valid({"Authorization": header}, token) is expected
            compare.assert_called_once_with(header.encode(), f"Bearer {token}".encode())
            compare.reset_mock()
