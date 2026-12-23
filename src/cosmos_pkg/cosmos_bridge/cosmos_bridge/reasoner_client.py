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
    EXPLAIN_PROMPT,
    EXPLORE_PROMPT,
    EXPLORE_SCHEMA,
    PROMPT,
    RECALL_PROMPT,
    SCAN_PROMPT,
    SCHEMA,
    VERIFY_PROMPT,
    VERIFY_SCHEMA,
    Decision,
    DecisionError,
    parse_decision,
    parse_explore_point,
    parse_recall,
    parse_scan,
    parse_target_name,
    parse_verify,
    recall_schema,
    scan_schema,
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

    def scan_body(self, jpeg: bytes, max_items: int) -> dict:
        """Build the "what objects are visible" request for one frame."""
        body = self._body(
            jpeg,
            SCAN_PROMPT.format(max_items=max_items),
            "scan",
            scan_schema(max_items),
        )
        # ~60 tokens for the scene sentence, ~25 per object listed
        body["max_tokens"] = 80 + 28 * max_items
        return body

    def scan(
        self, jpeg: bytes, max_items: int, timeout: float
    ) -> tuple[str, list[tuple[str, tuple[int, int]]]]:
        """Ask what the scene is, and which objects are in it and where.

        Args:
            jpeg: The camera frame.
            max_items: Most objects to list; each adds about 1 s of answer.
            timeout: Seconds to wait; longer than a decision's.

        Raises:
            ReasonerError: As for decide.
        """
        content = self._message(self.scan_body(jpeg, max_items), timeout).get("content")
        content = content or ""
        try:
            return parse_scan(content)
        except DecisionError as exc:
            raise ReasonerError(str(exc)) from exc

    def explain_body(self, jpeg: bytes, target: str) -> dict:
        """Build a free-text, thinking-on request about where `target` is."""
        body = self._body(jpeg, EXPLAIN_PROMPT.format(target=target), "explain", {})
        del body["response_format"]
        body["chat_template_kwargs"] = {"enable_thinking": True}
        body["max_tokens"] = 1024  # thinking text counts towards the cap
        return body

    def explain(self, jpeg: bytes, target: str, timeout: float) -> tuple[str, str]:
        """Ask the reasoner to think aloud about `target`; for display only.

        Args:
            jpeg: The camera frame.
            target: What the rover was asked to reach.
            timeout: Seconds to wait; thinking takes far longer than decide.

        Returns:
            The thinking text (empty if the server returns none) and the answer.

        Raises:
            ReasonerError: As for decide.
        """
        message = self._message(self.explain_body(jpeg, target), timeout)
        thinking = message.get("reasoning_content") or message.get("reasoning") or ""
        return thinking, message.get("content") or ""

    def recall_body(self, target: str, places: list[str], think: bool) -> dict:
        """Build a text-only request choosing a remembered place for `target`."""
        listing = "\n".join(f"{i}: {p}" for i, p in enumerate(places))
        text = RECALL_PROMPT.format(target=target, places=listing)
        body = {
            "model": self._model,
            "messages": [{"role": "user", "content": text}],
            "max_tokens": 4096 if think else 40,
            "temperature": 0.0,
            "chat_template_kwargs": {"enable_thinking": think},
            "response_format": {
                "type": "json_schema",
                "json_schema": {"name": "recall", "schema": recall_schema(len(places))},
            },
        }
        return body

    def recall(
        self, target: str, places: list[str], think: bool, timeout: float
    ) -> tuple[list[int], str]:
        """Ask which remembered places `target` is most likely at.

        Args:
            target: What the rover was asked to reach.
            places: One line per remembered object or view.
            think: Let the model reason before answering; slower.
            timeout: Seconds to wait.

        Returns:
            The chosen indices, best first, and the model's reasoning text
            ("" when thinking is off).

        Raises:
            ReasonerError: As for decide.
        """
        message = self._message(self.recall_body(target, places, think), timeout)
        thinking = message.get("reasoning_content") or message.get("reasoning") or ""
        try:
            return parse_recall(message.get("content") or "", len(places)), thinking
        except DecisionError as exc:
            raise ReasonerError(str(exc)) from exc

    def verify(self, jpeg: bytes, target: str, timeout: float) -> bool:
        """Ask whether `target` really is in the frame.

        Raises:
            ReasonerError: As for decide.
        """
        body = self._body(
            jpeg, VERIFY_PROMPT.format(target=target), "verify", VERIFY_SCHEMA
        )
        body["max_tokens"] = 12
        content = self._message(body, timeout).get("content") or ""
        try:
            return parse_verify(content)
        except DecisionError as exc:
            raise ReasonerError(str(exc)) from exc

    def _post(self, body: dict) -> str:
        """Send one request and return the answer text."""
        return self._message(body, self._timeout).get("content") or ""

    def _message(self, body: dict, timeout: float) -> dict[str, Any]:
        """Send one request and return the reply message."""
        try:
            response = self._session.post(self._url, json=body, timeout=timeout)
            response.raise_for_status()
            message: dict[str, Any] = response.json()["choices"][0]["message"]
        except (requests.RequestException, KeyError, IndexError, ValueError) as exc:
            raise ReasonerError(str(exc)) from exc
        return message
