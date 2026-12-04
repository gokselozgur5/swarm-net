"""Contract tests for Thor OpenAI-compatible LLM planner and offline fallback."""

import json
import unittest
from unittest.mock import MagicMock, patch
from urllib import error as urlerror

from swarm_net.llm_planner import LLMPlanner

THOR_ENDPOINT = "http://192.168.88.55:11434/v1/chat/completions"
THOR_MODEL = "qwen3-coder:30b"


def _mock_openai_response(plan_payload: dict) -> MagicMock:
    """Build a mocked urllib response carrying an OpenAI choices payload."""
    body = {"choices": [{"message": {"content": json.dumps(plan_payload)}}]}
    mock_resp = MagicMock()
    mock_resp.read.return_value = json.dumps(body).encode("utf-8")
    mock_resp.__enter__.return_value = mock_resp
    return mock_resp


class TestThorLLME2E(unittest.TestCase):
    """Contract tests for local Thor OpenAI-compatible endpoint and fallback."""

    def setUp(self) -> None:
        self.planner = LLMPlanner(
            endpoint=THOR_ENDPOINT,
            model=THOR_MODEL,
            api_key="thor-local-key",
            timeout_s=2.0,
        )


if __name__ == "__main__":
    unittest.main()
