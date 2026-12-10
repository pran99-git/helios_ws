"""HTTP client for the Cosmos3-Edge reasoner served by vLLM.

No ROS imports. The server is OpenAI-compatible, so a request is one chat
completion carrying the camera frame as a base64 data URL.
"""

from __future__ import annotations

import base64
from typing import Any

import requests

from cosmos_bridge.decision import (
    DESCRIBE_PROMPT,
    DESCRIBE_SCHEMA,
    EXPLORE_PROMPT,
    EXPLORE_SCHEMA,
    PROMPT,
    SCHEMA,
    Decision,
    DecisionError,
    parse_decision,
    parse_explore_point,
    parse_target_name,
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
        """Build the "where is the target" request for one frame."""
        return self._body(jpeg, PROMPT.format(target=target), "decision", SCHEMA)

    def explore_body(self, jpeg: bytes, target: str) -> dict:
        """Build the "which way to look for the target" request for one frame."""
        return self._body(
            jpeg, EXPLORE_PROMPT.format(target=target), "explore", EXPLORE_SCHEMA
        )

    def describe_body(self, jpeg: bytes) -> dict:
        """Build the "name what this photo shows" request for a goal image."""
        return self._body(jpeg, DESCRIBE_PROMPT, "describe", DESCRIBE_SCHEMA)

    def _body(self, jpeg: bytes, text: str, name: str, schema: dict[str, Any]) -> dict:
        """Build one chat completion request with a schema-constrained answer.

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
                        {"type": "text", "text": text},
                    ],
                }
            ],
            "max_tokens": self._max_tokens,
            "temperature": 0.0,
            "chat_template_kwargs": {"enable_thinking": False},
            "response_format": {
                "type": "json_schema",
                "json_schema": {"name": name, "schema": schema},
            },
        }

    def decide(self, jpeg: bytes, target: str) -> Decision:
        """Ask where `target` is in the JPEG-encoded frame.

        Raises:
            ReasonerError: On a transport failure, an HTTP error, or an
                answer that breaks the schema.
        """
        content = self._post(self.request_body(jpeg, target))
        try:
            return parse_decision(content)
        except DecisionError as exc:
            raise ReasonerError(str(exc)) from exc

    def explore_point(self, jpeg: bytes, target: str) -> tuple[int, int]:
        """Ask where in the frame to head to find `target`, as a 0-1000 grid point.

        Raises:
            ReasonerError: As for decide.
        """
        content = self._post(self.explore_body(jpeg, target))
        try:
            return parse_explore_point(content)
        except DecisionError as exc:
            raise ReasonerError(str(exc)) from exc

    def describe(self, jpeg: bytes) -> str:
        """Turn a reference photo into a target phrase for decide.

        Raises:
            ReasonerError: As for decide.
        """
        content = self._post(self.describe_body(jpeg))
        try:
            return parse_target_name(content)
        except DecisionError as exc:
            raise ReasonerError(str(exc)) from exc

    def _post(self, body: dict) -> str:
        """Send one request and return the answer text."""
        try:
            response = self._session.post(self._url, json=body, timeout=self._timeout)
            response.raise_for_status()
            content = response.json()["choices"][0]["message"]["content"]
        except (requests.RequestException, KeyError, IndexError, ValueError) as exc:
            raise ReasonerError(str(exc)) from exc
        return content or ""
