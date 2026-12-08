from email.message import Message
from io import BytesIO
from unittest.mock import Mock, patch

import pytest

from swarm_net import foxglove_live_server as preview


@pytest.mark.parametrize("authorized,media,length,body,status", [
    (False, "application/json", "2", b"{}", 401),
    (True, "text/plain", "2", b"{}", 415),
    (True, "application/json", "99999", b"", 413),
    (True, "application/json", "2", b"{", 400),
    (True, "application/json", "1", b"{", 400),
    (True, "application/json", "2", b"{}", 400),
])
def test_invalid_prompt_is_rejected_before_planning(authorized, media, length, body, status):
    with patch.object(preview, "ThreadingHTTPServer") as server, patch(
        "swarm_net.llm_planner.LLMPlanner"
    ) as planner:
        preview._serve_prompts({}, "test-token")
    handler_type = server.call_args.args[1]
    handler = object.__new__(handler_type)
    handler.path = "/prompt"
    handler.headers = Message()
    handler.headers["Content-Type"] = media
    handler.headers["Content-Length"] = length
    if authorized:
        handler.headers["Authorization"] = "Bearer test-token"
    handler.rfile = BytesIO(body)
    handler.send_error = Mock()
    handler.do_POST()
    assert handler.send_error.call_args.args[0] == status
    planner.return_value.plan.assert_not_called()
