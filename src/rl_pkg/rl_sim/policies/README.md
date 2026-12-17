# policies

Trained policies worth keeping. `runs/` is gitignored and holds every
experiment; this folder holds only the ones that are the best known result
for something, so they survive a `rm -rf runs/`.

A policy here is never overwritten by a later run that scores lower. Add a
new name instead.

```
 train/ppo.py ──► runs/<run>/final.zip ──copy──► policies/<name>.zip
                                                       │
                              tools/export_onnx.py ◄───┘  (verifies the export)
                                                       │
                                                       ▼
                                              policies/<name>.onnx ──► rl_bridge
```

## What is here

| File | Source run | Status |
|---|---|---|
| `tracker_v3.zip` | `lin_stage1_20261203_094946` | **Current; the one to deploy** |
| `tracker_v3_best.zip` | same, `best/` checkpoint | The eval-selected checkpoint |
| `tracker_v3.onnx` | exported from `tracker_v3.zip` | What `rl_bridge` runs |
| `tracker_v1.zip`, `tracker_v1_best.zip`, `tracker_v1.onnx` | `rover_ppo_20261115_234708` | Archived |
| `tracker_v2.zip`, `tracker_v2_best.zip`, `tracker_v2.onnx` | `weave_xt25_20261130_132310` | Archived |

The `.onnx` is the actor alone, with no critic. `tools/export_onnx.py`
checks it against the `.zip` before writing it (tolerance 1e-05; tracker_v3
agrees to 4e-07).

**tracker_v1 and tracker_v2 are not deployable.** They were trained on a
narrower velocity envelope (vy ±0.02 m/s, braking -0.50 m/s², non-linear vx
mapping). Under the current envelope `rl_bridge`, `eval/play.py` and
`eval/regression.py` rescale their actions and observations, so all three
run them wrongly.

## tracker_v3

Trained in the current envelope (vy ±0.15 m/s, braking -0.65 m/s²) with the
linear vx mapping, blinded yaw feedback, wheel slip, lidar range noise and
three of twelve workers on depot long routes. No `speed_scale` leash and no
`misalign` term.

Scored with `eval/regression.py --blind` (50 episodes per scenario) and
`eval/play.py --blind` on the big maps (240 s limit):

| Check | Result | Floor or gate |
|---|---|---|
| lab | 94% | 90% |
| cluttered-clean | 100% | 85% |
| cluttered-stale | 74% | 60% |
| corridor | 94% | 85% |
| depot | 90% | none |
| warehouse | 76% | none |
| wz reversals/s, open room | 1.39 | 1.5, passes |
| wz RMS, open room | 0.171 rad/s | 0.14, fails |

As `rl_bridge` runs it (`--replan 1.0`):

| `speed_scale` | lab | cluttered-clean | cluttered-stale | corridor | reversals/s | wz RMS |
|---|---|---|---|---|---|---|
| 1.0 | 96% | 100% | 70% | 94% | 1.48 | 0.156 |
| 0.6 | 88% | 96% | 70% | 90% | 0.94 | 0.111 |

At `speed_scale` 0.6 it passes both weave gates, so that is the deployed
setting.

| Known limit | Effect |
|---|---|
| Yaw swing | Above the amplitude gate at full speed |
| Long-route parking | With clutter close by, the deterministic policy can hold its vx output just below -1, where every value clips to standstill. Most big-map failures are this, not collisions |
| Obstacle avoidance unproven | It follows the planner's collision-free route; keep Nav2 behind it through `rl_supervisor` |

## Reproducing

```bash
cd src/rl_pkg/rl_sim
env -u PYTHONPATH ../../../.venvs/rl_train/bin/python train/ppo.py --name lin_stage1
```

`train/config/rover_ppo.yaml` as committed is the tracker_v3 configuration.
