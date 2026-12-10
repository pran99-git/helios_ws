"""HTTP client for voice_server. No ROS imports."""

from __future__ import annotations

import requests


class SttError(RuntimeError):
    """The speech-to-text server could not be reached or gave no transcript."""


def transcribe(base_url: str, pcm: bytes, timeout: float) -> str:
    """Sends one utterance and returns the transcript.

    Args:
        base_url: Server root, e.g. "http://127.0.0.1:8001".
        pcm: Signed 16-bit little-endian mono samples at 16 kHz.
        timeout: Seconds to wait for the answer.

    Raises:
        SttError: On a transport failure, an HTTP error or a malformed reply.
    """
    try:
        response = requests.post(
            base_url.rstrip("/") + "/transcribe",
            data=pcm,
            headers={"Content-Type": "application/octet-stream"},
            timeout=timeout,
        )
        response.raise_for_status()
        text = response.json()["text"]
    except (requests.RequestException, KeyError, ValueError) as exc:
        raise SttError(str(exc)) from exc
    if not isinstance(text, str):
        raise SttError(f"transcript is not text: {text!r}")
    return text
