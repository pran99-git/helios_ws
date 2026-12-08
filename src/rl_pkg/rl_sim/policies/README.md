# policies

Trained policies worth keeping. `runs/` is gitignored and holds every
experiment; this folder holds only the ones that are the best known result
for something, so they survive a disk wipe and a `rm -rf runs/`.

A policy here must never be overwritten by a later run that scores lower.
Add a new name instead.

## What is here

| File | Source run | What it is good at |
|---|---|---|
| `tracker_v1.zip` | `rover_ppo_20261115_234708` | Route tracking |
| `tracker_v1_best.zip` | same, `best/` checkpoint | The eval-selected checkpoint |
| `tracker_v1.onnx` | exported from `tracker_v1.zip` | The same policy, for the robot |
| `tracker_v2.zip` | `weave_xt25_20261130_132310` | Tracking with a narrower yaw swing |
| `tracker_v2_best.zip` | same, `best/` checkpoint | The eval-selected checkpoint |
| `tracker_v2.onnx` | exported from `tracker_v2.zip` | The same policy, for the robot |
| `tracker_v3.zip` | `lin_stage1_20261203_094946` | Tracking in the current envelope; the one to deploy |
| `tracker_v3_best.zip` | same, `best/` checkpoint | The eval-selected checkpoint |
| `tracker_v3.onnx` | exported from `tracker_v3.zip` | The same policy, for the robot |

The `.onnx` is the actor alone, with no critic, and is what `rl_bridge` runs.

**tracker_v1 and tracker_v2 are archived, not deployable.** Both were
trained with vy ±0.02 m/s and -0.50 m/s² braking, before the envelope moved
to Nav2's values (vy ±0.15 m/s, braking -0.65 m/s²). Under the current
envelope their strafe output is 7.5x larger and their observation rescales,
so `rl_bridge`, `eval/play.py` and `eval/regression.py` all run them wrongly.
The vx action now maps linearly onto 0..0.40 m/s, which they were not
trained on either.
Their numbers below were measured in the old envelope and stand as targets
for the next policy.
Regenerate it with `tools/export_onnx.py`, which verifies the export against
the `.zip` before writing it. Measured agreement for tracker_v1: 4e-07 on
`cluttered` and 5e-07 on the lab map; for tracker_v2: 4e-07 on `cluttered`;
for tracker_v3: 3e-07 on `cluttered` and 4e-07 on the lab map. The tolerance
is 1e-05.

### tracker_v1

Route following on the saved lab map
(`slam_toolbox_lab_indoor_run_with_VIO_feed`), over **500 episodes**:

| | |
|---|---|
| Success | **468/500, 93.6%** |
| 95% interval | 91.1% to 95.4% |
| Mean episode | 396 steps |
| Achievable ceiling | 94% |

The ceiling is what a pure-pursuit controller reaches using the same
estimated pose and the 0.5 m carrot. Ground-truth pure pursuit gets 98%,
but nothing driving from the estimate can reach that.

| scenario | success | episodes |
|---|---|---|
| lab map | 93.6% | 500 |
| cluttered | 100% | 100 |
| corridor | 96% | 100 |

**What it cannot do.** Obstacle avoidance. The planner hands it a
collision-free route and it follows that route; replacing its whole scan
with random noise costs nothing measurable. It is a tracker, not a
navigator, and the fallback controller is not optional behind it.

**It weaves.** 3.83 wz sign reversals/s, against a 1.5 gate. Blinding
observation channels 69 and 72 at inference brings that to 2.43 at no cost
in success, which is why `rl_bridge` does it by default.

### tracker_v2

Trained as deployed: yaw delay of 192 to 336 ms, a per-episode
`speed_scale` of 0.6 to 1.0, and the `cruise_yaw` term. Replanning was off.

Scored with `eval/regression.py --blind`, 50 episodes per scenario, against
tracker_v1 under the same flags:

| | v1 at 1.0 | v2 at 1.0 | v1 at 0.6 | v2 at 0.6 |
|---|---|---|---|---|
| wz RMS, rad/s (gate 0.14) | 0.489 | **0.129** | 0.190 | **0.136** |
| wz reversals/s (gate 1.5) | 1.11 | 1.47 | 1.48 | **0.78** |
| lab | **80%** | 64% | **68%** | 48% |
| corridor | **92%** | 74% | **86%** | 70% |
| cluttered-clean | 92% | 92% | 96% | 94% |
| cluttered-stale | 72% | 70% | 70% | 70% |

**What it is for.** Testing whether the narrower yaw swing carries over to
the ground. It is the first policy to pass both weave gates.

**What it costs.** Success in tight spaces. Run it in open space with wide
turns, not on cluttered routes, and keep tracker_v1 as the default.

### tracker_v3

Trained in the current envelope (vy ±0.15 m/s, braking -0.65 m/s²) with the
linear vx mapping, blinded yaw feedback, wheel slip, lidar range noise and
three of twelve workers on depot long routes. No `speed_scale` leash and no
`misalign` term.

Scored blind with `eval/regression.py --blind`, 50 episodes per scenario,
and with `eval/play.py --blind` on the big maps (240 s limit):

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

As `rl_bridge` runs it, with `--replan 1.0`:

| `speed_scale` | lab | cluttered-clean | cluttered-stale | corridor | reversals/s | wz RMS |
|---|---|---|---|---|---|---|
| 1.0 | 96% | 100% | 70% | 94% | 1.48 | 0.156 |
| 0.6 | 88% | 96% | 70% | 90% | 0.94 | 0.111 |

**What it is for.** The default tracker for `rl_bridge`. At `speed_scale`
0.6 it passes both weave gates.

**Known limits.** The yaw swing is wider than the amplitude gate allows.
On long routes with clutter close by, the deterministic policy can park
with its vx output just below -1, where every value clips to standstill;
most big-map failures are this, not collisions.

## Reproducing

tracker_v3 used `train/config/rover_ppo.yaml` as committed with
`train/ppo.py --name lin_stage1`. tracker_v1 was trained with `cross_track`
at -0.25, no `approach` term, and staleness off. tracker_v2 used `train/config/rover_ppo.yaml` as committed with
`train/ppo.py --name weave_xt25 --set reward.cross_track=-0.25`.

Two later changes each made it worse, both measured on the lab map:

| Change | Lab success | Episodes |
|---|---|---|
| tracker_v1 | 93.6% | 500 |
| plus four reward changes | 26% | 100 |
| plus the pose-jitter cadence fix alone | 77.2% | 500 |

The jitter fix is kept in the simulator regardless, because it is measured
truth about AMCL rather than a tuning choice. It means the next policy has
to re-earn this ground on a more honest simulator, not that this number was
wrong.
