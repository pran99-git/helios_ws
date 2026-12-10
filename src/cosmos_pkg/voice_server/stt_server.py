"""Speech-to-text over HTTP for the rover's voice commands.

Runs outside ROS in its own virtualenv, so faster-whisper's dependencies never
meet the ROS interpreter. One request is one push-to-talk utterance:

    POST /transcribe   body: raw PCM, signed 16-bit little-endian, 16 kHz, mono
                       reply: {"text": "...", "audio_s": 1.9, "latency_s": 0.7}
    GET  /health       reply: {"ok": true}

Usage:
    .venvs/voice/bin/python src/cosmos_pkg/voice_server/stt_server.py
"""

from __future__ import annotations

import argparse
import json
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
from faster_whisper import WhisperModel

SAMPLE_RATE = 16000  # Hz, what Whisper expects and what voice_bridge records
MAX_SECONDS = 15.0  # longest utterance accepted; a command is a few seconds


def transcribe(model: WhisperModel, pcm: bytes) -> str:
    """Transcribes one utterance.

    Args:
        model: The loaded Whisper model.
        pcm: Signed 16-bit little-endian mono samples at SAMPLE_RATE.

    Returns:
        The transcript, segments joined by spaces.
    """
    # int16 full scale is 32768; Whisper takes float32 in [-1, 1].
    audio = np.frombuffer(pcm, dtype=np.int16).astype(np.float32) / 32768.0
    # Greedy decoding without context: an utterance is short and stands
    # alone, and conditioning on earlier text invites repeated phrases.
    segments, _ = model.transcribe(
        audio, language="en", beam_size=1, condition_on_previous_text=False
    )
    return " ".join(s.text.strip() for s in segments).strip()


def make_handler(model: WhisperModel) -> type[BaseHTTPRequestHandler]:
    """Builds the request handler class bound to one model."""

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self) -> None:
            """Answers the health check."""
            if self.path == "/health":
                self._reply(200, {"ok": True})
            else:
                self._reply(404, {"error": "not found"})

        def do_POST(self) -> None:
            """Transcribes one utterance."""
            if self.path != "/transcribe":
                self._reply(404, {"error": "not found"})
                return
            size = int(self.headers.get("Content-Length", 0))
            if size <= 0 or size % 2 or size > MAX_SECONDS * SAMPLE_RATE * 2:
                self._reply(
                    400, {"error": f"expected 16-bit PCM up to {MAX_SECONDS:.0f} s"}
                )
                return
            pcm = self.rfile.read(size)
            start = time.monotonic()
            text = transcribe(model, pcm)
            self._reply(
                200,
                {
                    "text": text,
                    "audio_s": round(size / 2 / SAMPLE_RATE, 2),
                    "latency_s": round(time.monotonic() - start, 3),
                },
            )

        def _reply(self, status: int, body: dict) -> None:
            data = json.dumps(body).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def log_message(self, format: str, *args: object) -> None:
            """Silences per-request logging; the client reports outcomes."""

    return Handler


def main() -> None:
    """Loads the model and serves until interrupted."""
    ws = Path(__file__).resolve().parents[3]
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--model-dir", default=str(ws / "models/whisper/base.en"))
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8001)
    # Four of the Orin's twelve cores: a command transcribes in about 0.7 s,
    # and the rest stay with the sensors and the planners.
    parser.add_argument("--threads", type=int, default=4)
    args = parser.parse_args()
    model = WhisperModel(
        args.model_dir, device="cpu", compute_type="int8", cpu_threads=args.threads
    )
    server = ThreadingHTTPServer((args.host, args.port), make_handler(model))
    print(
        f"voice_server: {args.model_dir} on http://{args.host}:{args.port}", flush=True
    )
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
