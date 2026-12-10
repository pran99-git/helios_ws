"""HTTP client for the Cosmos3-Edge reasoner served by vLLM.

No ROS imports. The server is OpenAI-compatible, so a request is one chat
completion carrying the camera frame as a base64 data URL.
"""

from __future__ import annotations

import base64

import requests

from cosmos_bridge.decision import (
    PROMPT,
    SCHEMA,
    Decision,
    DecisionError,
    parse_decision,
)


class ReasonerError(RuntimeError):
    """The reasoner could not be reached or gave no usable answer."""


class ReasonerClient:
    """Asks the reasoner where a named target is in one camera frame.

    Args:
        base_url: Server root, e.g. "http://127.0.0.1:8000".
        model: The name the server was started with (--served-model-name).
        timeout: Seconds to wait for one answer.
        max_tokens: Cap on the answer length. A schema answer is ~30 tokens;
            the cap only bounds a misbehaving server.
    """

    def __init__(
        self, base_url: str, model: str, timeout: float, max_tokens: int = 96
    ) -> None:
        self._url = base_url.rstrip("/") + "/v1/chat/completions"
        self._model = model
        self._timeout = timeout
        self._max_tokens = max_tokens
        self._session = requests.Session()

    def request_body(self, jpeg: bytes, target: str) -> dict:
        """Build the chat completion request for one frame and target.

        Thinking is off: measured on the rover's own frames it was six times
        slower and grounded no better.
        """
        image_url = "data:image/jpeg;base64," + base64.b64encode(jpeg).decode()
        return {
            "model": self._model,
            "messages": [
                {
                    "role": "user",
                    "content": [
                        {"type": "image_url", "image_url": {"url": image_url}},
                        {"type": "text", "text": PROMPT.format(target=target)},
                    ],
                }
            ],
            "max_tokens": self._max_tokens,
            "temperature": 0.0,
            "chat_template_kwargs": {"enable_thinking": False},
            "response_format": {
                "type": "json_schema",
                "json_schema": {"name": "decision", "schema": SCHEMA},
            },
        }

    def decide(self, jpeg: bytes, target: str) -> Decision:
        """Ask where `target` is in the JPEG-encoded frame.

        Raises:
            ReasonerError: On a transport failure, an HTTP error, or an
                answer that breaks the schema.
        """
        try:
            response = self._session.post(
                self._url, json=self.request_body(jpeg, target), timeout=self._timeout
            )
            response.raise_for_status()
            content = response.json()["choices"][0]["message"]["content"]
        except (requests.RequestException, KeyError, IndexError, ValueError) as exc:
            raise ReasonerError(str(exc)) from exc
        try:
            return parse_decision(content or "")
        except DecisionError as exc:
            raise ReasonerError(str(exc)) from exc
