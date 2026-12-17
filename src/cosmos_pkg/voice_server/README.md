# voice_server

Speech-to-text for the rover's voice commands. A small HTTP server around
[faster-whisper](https://github.com/SYSTRAN/faster-whisper) running Whisper
`base.en` on the Orin's CPU. Not a ROS package (`COLCON_IGNORE`), and it runs
in its own virtualenv so its dependencies never meet the ROS interpreter.

## Architecture

```
  voice_bridge (ROS)                         voice_server (this, own venv)
  ┌────────────────────┐  POST /transcribe  ┌──────────────────────────────┐
  │ talk button held:  │  16 kHz int16 PCM  │ ThreadingHTTPServer          │
  │ record microphone  │ ─────────────────► │ faster-whisper, base.en int8 │
  │ released: send     │ ◄───────────────── │ 4 CPU threads, greedy decode │
  └────────────────────┘  {"text": ...}     └──────────────────────────────┘
```

Upstream: [`voice_bridge`](../voice_bridge/README.md) posts one utterance per
button press. Downstream: nothing; the server only answers.

## API

| Request | Body | Reply |
|---|---|---|
| `POST /transcribe` | raw PCM, signed 16-bit little-endian, 16 kHz, mono, at most 15 s | `{"text", "audio_s", "latency_s"}`; 400 if empty, odd-sized or too long |
| `GET /health` | none | `{"ok": true}` |

## Choosing the model

Measured on the Orin with eight synthesised commands, clean and with added
white noise:

| Model | Size | Median latency | Errors (16 clips) |
|---|---|---|---|
| tiny.en | 75 MB | 0.40 s | "cancel that" heard as "can't solve that" once; "stop" as "top" |
| **base.en** | 141 MB | **0.69 s** | "stop" as "top" only |
| small.en | 464 MB | 2.26 s | "stop" as "top" only |

`base.en` is the default: tiny makes command errors, and small is three times
slower for no gain here. Every size hears a lone "stop" as "top", so the
command parser treats "top" as stop. "Rover, stop" and "Stop." transcribe
correctly. None of this has been checked with a real microphone yet.

## Files

| File | What |
|---|---|
| `stt_server.py` | The HTTP server and transcription |
| `requirements.txt` | Pinned faster-whisper |
| `download_model.sh` | Fetches `base.en` at a pinned revision into `models/whisper/base.en` at the workspace root |

## Setup and run

```bash
cd ~/helios_ws/src/cosmos_pkg/voice_server

# once
python3 -m venv ~/helios_ws/.venvs/voice
~/helios_ws/.venvs/voice/bin/pip install -r requirements.txt
./download_model.sh                                  # 141 MB, needs the hf CLI

# each run
(unset PYTHONPATH; ~/helios_ws/.venvs/voice/bin/python stt_server.py)
curl -s localhost:8001/health
```

`unset PYTHONPATH` keeps ROS's Python packages out of the venv.

| Flag | Default | What |
|---|---|---|
| `--model-dir` | `models/whisper/base.en` | CTranslate2 model folder |
| `--host` | `127.0.0.1` | Listen address; local only by default |
| `--port` | `8001` | Listen port (`cosmos_server` uses 8000) |
| `--threads` | `4` | CPU threads for decoding |
