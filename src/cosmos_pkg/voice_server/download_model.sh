#!/bin/bash
# Fetches the Whisper base.en model (CTranslate2 format, 141 MB) at a pinned
# revision, so the server runs offline and every rover loads the same weights.
set -euo pipefail
WS="$(cd "$(dirname "$0")/../../.." && pwd)"
hf download Systran/faster-whisper-base.en \
    --revision 3d3d5dee26484f91867d81cb899cfcf72b96be6c \
    --local-dir "$WS/models/whisper/base.en"
