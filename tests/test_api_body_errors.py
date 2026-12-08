from unittest.mock import Mock, patch

import pytest

from swarm_net.api_server import SwarmRequestHandler


def handler_for(path, body):
    handler = Mock(path=path)
    handler._require_auth.return_value = True
    handler._read_json.return_value = body
    handler.api_state.detections_total = 0
    return handler


def test_json_decoder_depth_error_maps_to_invalid_body():
    handler = object.__new__(SwarmRequestHandler)
    handler.headers = {"Content-Length": "2"}
    handler.rfile = Mock()
    handler.rfile.read.return_value = b"{}"
    with patch("json.loads", side_effect=RecursionError), pytest.raises(ValueError):
        handler._read_json()


@pytest.mark.parametrize("field,path", [("confidence", "/vision/detect"), ("dt", "/swarm/step")])
@pytest.mark.parametrize("invalid", [None, [], {}, 10**400, float("inf"), True])
def test_rejected_numeric_body_returns_400_before_dispatch(field, path, invalid):
    handler = handler_for(path, {field: invalid})
    SwarmRequestHandler.do_POST(handler)
    assert handler._send_json.call_args.args[0] == 400
    handler.api_state.sim.step.assert_not_called()
    handler.api_state.record_detection.assert_not_called()
