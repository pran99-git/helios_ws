#!/usr/bin/env bash
# Fetch the Cosmos3-Edge reasoner weights into models/cosmos3-edge, pinned to one revision.
#
# Only the reasoner's files are fetched (7.3 GB). The full repository is 36 GB,
# most of it the video generator's VAE and example assets, which the reasoner
# never loads. Needs the `hf` CLI and a logged-in account (`hf auth login`);
# the model is not gated.
set -euo pipefail

REPO="nvidia/Cosmos3-Edge"
REVISION="6afc1256321c3a8e623d89be3bc5117a1e90f96b"  # model revision the bridge was validated against
WS_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
DEST="${WS_ROOT}/models/cosmos3-edge"

hf download "${REPO}" \
  --revision "${REVISION}" \
  --local-dir "${DEST}" \
  --include "*.json" "*.jinja" "vision_encoder/*" "transformer/*"

echo "Reasoner weights at ${DEST} (revision ${REVISION})"
