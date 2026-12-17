# cosmos_server

The Cosmos3-Edge reasoner, served by vLLM in Docker with an OpenAI-compatible
API on `127.0.0.1:8000`. Not a ROS package (`COLCON_IGNORE`).

Upstream: nothing but the weights on disk. Downstream:
[`cosmos_bridge`](../cosmos_bridge/README.md), its only client.

## Why Docker and not a virtualenv

The official `vllm/vllm-openai:cosmos3` image has an arm64 build that runs on
the Orin's GPU (sm_87) as is. It brings its own torch and CUDA 13.0 user
space, so nothing touches the ROS Python or the host's JetPack libraries.

```
  cosmos_bridge (ROS) ──HTTP──► 127.0.0.1:8000 ──► container cosmos3_edge
                                                     vLLM + Cosmos3-Edge
                                                     /model  (read-only mount of
                                                              models/cosmos3-edge)
```

## Files

| File | What |
|---|---|
| `compose.yaml` | The container and every server flag, each commented |
| `.env` | Model path, port, memory share, context length |
| `download_model.sh` | Fetches the reasoner's files at a pinned revision |

## Setup, once

```bash
hf auth login                                   # free account; the model is not gated
src/cosmos_pkg/cosmos_server/download_model.sh  # 7.3 GB
docker pull vllm/vllm-openai:cosmos3            # about 20 GB
```

The script fetches only the reasoner. The full model repository is 36 GB,
mostly the video generator, which the reasoner never loads. Weights land in
`models/cosmos3-edge/` at the workspace root, which is gitignored. The
container runs with `HF_HUB_OFFLINE=1`, so it never contacts the Hub.

## Run

```bash
cd src/cosmos_pkg/cosmos_server
docker compose up -d
docker compose logs -f     # wait for "Application startup complete", ~2.5 min
docker compose down        # frees the memory
```

The container does not restart on a crash, so a failed reasoner stays down and
visible (`reasoner: ...` notes in `/cosmos/decision`).

## Server flags that matter

| Flag | Why |
|---|---|
| `--structured-outputs-config` with `disable_any_whitespace` | Without it about 1 answer in 8 pads itself with whitespace until the token cap. vLLM only accepts it with `backend` named |
| `--reasoning-parser=qwen3` | Lets thinking and a JSON schema work together. The bridge runs with thinking off, so this only matters for experiments |
| `--gpu-memory-utilization=0.25` | About 7.5 GB of the Orin's 32 GB unified memory. Weights take 4.7 GB; the rest is KV cache, far more than one request needs |
| `--max-model-len=8192` | One frame plus the prompt is about 1 to 2k tokens |
| `--max-num-seqs=2` | One live request plus headroom; the bridge never batches |
| loopback port only | The API has no authentication |

## Measured on the Orin

| | |
|---|---|
| Load time | ~2.5 min (5.5 s weights, the rest compilation and CUDA graphs) |
| One decision, thinking off, JSON schema | 0.8 s median, 2.7 s worst |
| Decode speed | 35 to 43 tokens/s |
| Thinking on | 6 s median, 14.5 s worst, no better answers |
