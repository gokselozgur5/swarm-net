"""Shared listener credentials must be provisioned before bind."""

import asyncio
import hmac
from http import HTTPStatus
from unittest.mock import patch

import pytest

from swarm_net.api_server import create_server
from swarm_net.service_auth import (
    TOKEN_ENV_VAR,
    credentials_valid,
    make_ws_process_request,
    query_token_valid,
    resolve_service_token,
)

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

    with patch("swarm_net.api_server.ThreadingHTTPServer", opened):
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


def test_ws_process_request_accepts_query_token_for_browser_clients():
    token = "browser-synthetic-token"
    handler = make_ws_process_request(token)
    browser_headers = {
        "Origin": "https://app.foxglove.dev",
        "Sec-WebSocket-Protocol": "foxglove.websocket.v1, foxglove.sdk.v1",
    }

    async def run():
        allowed = await handler(f"/?token={token}", browser_headers)
        wrong = await handler("/?token=wrong", browser_headers)
        missing = await handler("/", browser_headers)
        duplicate = await handler(f"/?token={token}&token={token}", browser_headers)
        return allowed, wrong, missing, duplicate

    with patch.object(hmac, "compare_digest", wraps=hmac.compare_digest) as compare:
        allowed, wrong, missing, duplicate = asyncio.run(run())

    assert allowed is None
    assert wrong[0] == HTTPStatus.UNAUTHORIZED
    assert missing[0] == HTTPStatus.UNAUTHORIZED
    assert duplicate[0] == HTTPStatus.UNAUTHORIZED
    assert compare.call_count >= 2


def test_empty_token_is_rejected():
    assert credentials_valid({"Authorization": "Bearer "}, "") is False
    assert query_token_valid("/?token=", "") is False
    handler = make_ws_process_request("")
    assert asyncio.run(handler("/?token=", {}))[0] == HTTPStatus.UNAUTHORIZED
