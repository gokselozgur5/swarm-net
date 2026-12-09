"""Shared credentials and bind defaults for local control services."""

from __future__ import annotations

import hmac
import os
from http import HTTPStatus
from typing import Any, Awaitable, Callable, Optional
from urllib.parse import parse_qs, urlsplit

DEFAULT_LOOPBACK_HOST = "127.0.0.1"
DEFAULT_FOXGLOVE_PORT = 8765
MAX_VISION_DETECTIONS = 4096
TOKEN_ENV_VAR = "SWARM_SERVICE_TOKEN"


def resolve_service_token(explicit: str | None = None) -> str:
    """Return a provisioned shared service token."""
    raw = explicit if explicit is not None else os.environ.get(TOKEN_ENV_VAR, "")
    token = raw.strip()
    if not token:
        raise ValueError(
            f"Set {TOKEN_ENV_VAR} or pass an explicit nonempty service token before starting the listener."
        )
    return token


def authorization_header(token: str) -> dict[str, str]:
    return {"Authorization": f"Bearer {token}"}


def credentials_valid(headers: Any, token: str) -> bool:
    if not isinstance(token, str) or not token:
        return False
    auth = headers.get("Authorization", "")
    if not isinstance(auth, str):
        return False
    return hmac.compare_digest(
        auth.encode("utf-8", errors="surrogatepass"),
        f"Bearer {token}".encode("utf-8", errors="surrogatepass"),
    )


def query_token_valid(path: str, token: str) -> bool:
    if not isinstance(token, str) or not token or not isinstance(path, str):
        return False
    values = parse_qs(urlsplit(path).query, keep_blank_values=True).get("token", [])
    if len(values) != 1:
        return False
    return hmac.compare_digest(
        values[0].encode("utf-8", errors="surrogatepass"),
        token.encode("utf-8", errors="surrogatepass"),
    )


def make_ws_process_request(
    token: str,
) -> Callable[[str, Any], Awaitable[Optional[tuple[HTTPStatus, list[tuple[str, str]], bytes]]]]:
    """Validate Authorization Bearer header or ?token=<token> query parameter."""

    async def process_request(path: str, request_headers: Any):
        if credentials_valid(request_headers, token) or query_token_valid(path, token):
            return None
        return HTTPStatus.UNAUTHORIZED, [], b"Unauthorized\n"

    return process_request


def foxglove_server_kwargs(token: str | None = None) -> dict[str, Any]:
    resolved = resolve_service_token(token)
    return {"compression": None, "process_request": make_ws_process_request(resolved)}