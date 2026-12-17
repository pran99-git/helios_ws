# rl_pkg

Reinforcement learning for the Helios rover. A route-following policy is
trained in MuJoCo, exported to ONNX, and run on the rover as its primary
controller, with Nav2 as the fallback.

This is an umbrella directory, like `perception_pkg`:

| Path | What | ROS package? |
|---|---|---|
| [`rl_sim/`](rl_sim) | Simulation, environment, training, evaluation, export | no (`COLCON_IGNORE`) |
| [`rl_bridge/`](rl_bridge/README.md) | Runs the policy on the rover; owns the shared observation contract | yes |
| [`rl_supervisor/`](rl_supervisor/README.md) | Goal routing: RL first, Nav2 on failure, stop when both fail | yes |

The current policy is [`rl_sim/policies/tracker_v3.onnx`](rl_sim/policies/README.md),
deployed at `speed_scale:=0.6`.

## Architecture

```
   TRAINING (no ROS, .venvs/rl_train)
   ┌──────────────────────────────────────────┐
   │  rl_sim/                                 │
   │    assets/helios.xml   the rover         │
   │    envs/               gymnasium env     │
   │    train/              PPO               │
   │    eval/               scenario suite    │
   │    tools/              ONNX export       │
   └───────────────────┬──────────────────────┘
                       │  policies/<name>.onnx
                       ▼
   DEPLOYMENT (ROS 2 Jazzy)
                /mission/goal_pose (cosmos_bridge, exploration, RViz)
                       │
                       ▼
                 rl_supervisor ──navigate_to_pose──► Nav2 ──► /cmd_vel_smoothed (10)
                       │ /rl/goal_pose  ▲ /rl/status                    │
                       ▼                │                               │
                 rl_bridge ─────────────┘                               │
                       │ /cmd_vel_rl (30)                               │
                       ▼                                                ▼
                 autonomy_mux ◄─────────────────────────────────────────┘
                       │
                       ▼
                 collision_monitor ─► twist_mux ─► /cmd_vel ─► roboclaw_driver
```

`/cmd_vel_rl` enters `autonomy_mux` at priority 30: above Nav2, so the policy
drives while it publishes, and below the joystick and e-stop in `twist_mux`,
so both stay hard overrides. When the policy fails, `rl_supervisor` hands the
same goal to Nav2.

### Why two halves

MuJoCo, `torch` and `gymnasium` pin `numpy 2.5.4`, which does not belong in
the interpreter that runs ROS 2 Jazzy nodes. Training lives in its own
virtualenv. The policy crosses back as an **ONNX file**, and `onnxruntime`
runs it inside the ROS node at 0.05 ms per call against a 48 ms control period.

### One contract, owned by the robot side

`contract.py`, `limits.py`, `poses.py` and `routes.py` live in `rl_bridge` and
import no ROS. `rl_sim` imports them (through `envs/deploy.py` and
`envs/route.py`), so training and deployment build the 73-value observation
with the same function. A second copy would fail silently: the policy keeps
returning plausible twists for the wrong question. `test_route.py` fails if
the path to `rl_bridge` moves or ROS leaks into those files.

## rl_sim layout

| Path | What |
|---|---|
| `assets/helios.xml` | The rover model (meshes generated into `assets/meshes/`, gitignored) |
| `envs/rover_env.py` | The gymnasium environment |
| `envs/scenarios.py`, `envs/occupancy.py` | Generated scenarios, or a saved `map_server` map as boxes |
| `envs/planner.py`, `envs/route.py` | Dijkstra route over the inflated grid, standing in for Nav2's planner |
| `envs/hardware.py` | Latency, slip, twist noise and pose jitter measured on the rover |
| `envs/lidar.py` | Laser scan plus the ZED depth fan |
| `envs/reward.py` | Reward terms and weights |
| `envs/deploy.py` | Imports the shared contract from `rl_bridge` |
| `train/ppo.py`, `train/config/rover_ppo.yaml` | PPO (Stable-Baselines3) and every hyperparameter |
| `eval/play.py` | Watch a policy drive |
| `eval/regression.py` | Score a policy over the scenario suite |
| `tools/export_onnx.py` | Export the actor and verify it against the `.zip` |
| `tools/decimate_meshes.py` | Shrink the CAD meshes under MuJoCo's face limit |
| `verify_install.py` | Check the venv, optional `--bench` |
| `policies/` | Policies worth keeping, see [its README](rl_sim/policies/README.md) |
| `runs/` | Every training run, gitignored |
| `test/` | pytest suite |

## Design choices

### Route follower, not goal seeker

The policy follows a **planned route**; a planner (Nav2's `planner_server` on
the rover, `envs/planner.py` in sim) finds it. A policy steering at a
straight-line goal bearing drives into any dead end facing the goal, because
"dead end" is nowhere in its observation. On a U-shaped trap, straight-line
progress pays +1.10 for driving in; route progress pays zero.

### Physics on the CPU

Benchmarked on the AGX Orin, 4 ms timestep:

| Backend | Config | Throughput |
|---|---|---|
| **MuJoCo CPU** | **12 threads** | **2,966,925 steps/s** |
| MuJoCo CPU | 1 thread | 198,615 steps/s |
| `mujoco-warp` | `cuda:0`, 4096 worlds | 22,745 steps/s |

The rover is 3 degrees of freedom with one colliding box, too cheap for
batched GPU physics to pay off. `mujoco-warp` is installed but not used for
training. The PPO network does train on the GPU, since the Orin's memory is
unified.

| Training stage | Rate |
|---|---|
| PPO end to end, full realism | 803 fps (1.5 M steps in about 31 min) |
| Real map instead of generated obstacles | 17% slower than synthetic |

### Hardware realism

`envs/hardware.py` reproduces the rover's **observation**, not its pipeline.
Its constants come from the recorded bags in `datasets/vla_runs/`:

| Quantity | Measured |
|---|---|
| `cmd_vel` to odometry lag, `vx` / `wz` | 230 ms / 300 ms |
| `cmd_vel_rl` to odometry delay, `wz` | 264 ms (p10 252, p90 288) |
| Settled twist noise sd (vx, vy, wz) | 0.0009, 0.0022, 0.0037 |
| EKF impulse spikes | to 8.63 m/s, decaying 0.79 per 33 ms |
| `map -> odom` correction | 12 mm median every 0.27 s; worst 6.14 m |

| Estimated, not measured | Range |
|---|---|
| Wheel slip (fraction delivered) | vx 0.95 to 1.00, vy 0.70 to 1.00, wz 0.90 to 1.00, per episode |
| Lidar range noise | sd 0.02 m per beam (UST-10LX datasheet) |

Latency is a **delay line**, redrawn each episode: 48 to 240 ms on `vx`/`vy`,
192 to 336 ms on `wz`. There is no EKF in sim; `TwistEstimator` reproduces its
output instead. The policy observes the estimated pose (including rare large
jumps) but is rewarded on the true one, so it cannot learn to exploit
localisation error.

### Depth fused into the scan

Nav2's local costmap fuses the laser with the ZED cloud, and so does the
policy's scan. The laser plane sits at 0.196 m; `DepthFan` in `envs/lidar.py`
adds hits between 0.036 and 0.50 m height, out to 2.5 m, across the ZED's
110 degrees. Scenarios add low obstacles (orange in the viewer) that only the
depth fan sees.

### Trained as deployed

Switches in `train/config/rover_ppo.yaml` reproduce what `rl_bridge` does on
the rover:

| Setting | What `rl_bridge` does | In the training config |
|---|---|---|
| `blind_yaw_feedback` | Zeroes channels 69 and 72 | on |
| `speed_scale` | Scales the published twist, not the commanded channel | `[1.0, 1.0]` |
| `replan_period` | Plans a fresh route every second | off: with it on, PPO settles on standing still |

### The robot model

`assets/helios.xml` mirrors `helios_description`'s URDF in two layers:

| Layer | Geometry |
|---|---|
| Visual | The CAD meshes, `contype=0` |
| Collision | One box, Nav2's 0.38 x 0.38 m footprint |

There are no wheels in the physics. The sim takes the body twist directly as
`slide x`, `slide y`, `hinge z`, because
[`mecanum_kinematics.py`](../low_level_control_pkg/roboclaw/mecanum_kinematics.py)
already turns `/cmd_vel` into wheel commands on the rover. Dimensions are
copied from `helios_description/urdf/`, which stays the source of truth.

## Setup

```bash
cd ~/helios_ws

# 1. the virtualenv
python3 -m venv .venvs/rl_train
.venvs/rl_train/bin/pip install --upgrade pip
.venvs/rl_train/bin/pip install -r src/rl_pkg/rl_sim/requirements.txt

# 2. the meshes (required: MuJoCo rejects STLs over 200,000 faces)
cd src/rl_pkg/rl_sim
env -u PYTHONPATH ../../../.venvs/rl_train/bin/python tools/decimate_meshes.py

# 3. check it
env -u PYTHONPATH ../../../.venvs/rl_train/bin/python verify_install.py --bench
```

**Always scrub `PYTHONPATH`.** A sourced ROS workspace puts
`/opt/ros/jazzy/lib/python3.12/site-packages` ahead of the venv.
`verify_install.py` warns when it does.

The ROS packages build with colcon as usual; see
[`rl_bridge`](rl_bridge/README.md#build) and
[`rl_supervisor`](rl_supervisor/README.md#build-and-run).

## Look at the model

```bash
cd src/rl_pkg/rl_sim
env -u PYTHONPATH ../../../.venvs/rl_train/bin/python -m mujoco.viewer \
    --mjcf=assets/helios.xml
```

Needs the Jetson's own display. Keys `2` and `3` toggle the visual and
collision layers.

## Train

```bash
cd src/rl_pkg/rl_sim

# smoke test
env -u PYTHONPATH ../../../.venvs/rl_train/bin/python train/ppo.py \
    --name smoke --timesteps 40000

# full run with the committed config
env -u PYTHONPATH ../../../.venvs/rl_train/bin/python train/ppo.py --name tracker

# watch it, from another terminal
../../../.venvs/rl_train/bin/tensorboard --logdir runs/
```

| Flag | Use |
|---|---|
| `--config` | Another config file |
| `--timesteps` | Override `run.total_timesteps` (1.5 M) |
| `--name` | Run folder name; a timestamp is appended |
| `--init <zip>` | Start from an earlier policy's weights |
| `--set key=value` | Override one config value, e.g. `reward.cross_track=-0.25` |

Three of the 12 workers drive Nav2's `depot` map (`run.long_route_*`), so
routes longer than the 14 m remaining-route saturation are trained, not met
for the first time on a big map. To train in your own room, set
`run.scenario` to a saved map's absolute `.yaml` path.

Each run writes `runs/<name>_<timestamp>/`: `config.yaml`, `best/best_model.zip`,
`checkpoints/` (every 250 k steps), `tb/`, `progress.csv` and `final.zip`.
Ctrl-C saves before exiting.

| Health signal in `progress.csv` | Healthy |
|---|---|
| `train/explained_variance` | climbs toward 0.8 |
| `train/approx_kl` | 0.01 to 0.03 |
| `health/vx_below_min` | falls; it is the share of forward actions clipped to standstill |

`envs/reward.py` is the file to iterate on first.

## Watch and score

```bash
cd src/rl_pkg/rl_sim

# on the Jetson's display
env -u PYTHONPATH ../../../.venvs/rl_train/bin/python eval/play.py \
    runs/<run>/best/best_model.zip --scenario cluttered

# over SSH: write PNG frames instead
env -u PYTHONPATH MUJOCO_GL=egl ../../../.venvs/rl_train/bin/python \
    eval/play.py runs/<run>/best/best_model.zip --frames /tmp/frames

# score as rl_bridge runs it
env -u PYTHONPATH ../../../.venvs/rl_train/bin/python eval/regression.py \
    policies/<p>.zip --blind --replan 1.0 --speed-scale 0.6
```

The route is drawn in green and the goal as a magenta sphere. Red obstacles
are tall enough for the laser; orange ones only the depth fan sees. Omit the
policy to watch random actions.

| `play.py` flag | Use |
|---|---|
| `--scenario` | Suite name or a map `.yaml` (default `cluttered`) |
| `--episodes` | How many to run (default 5) |
| `--blind`, `--speed-scale` | Run as `rl_bridge` does |
| `--speed` | Multiple of real time |
| `--camera`, `--stride`, `--frames` | View and frame output |

## Deploy

```bash
cd src/rl_pkg/rl_sim
env -u PYTHONPATH ../../../.venvs/rl_train/bin/python \
    tools/export_onnx.py policies/<policy>.zip
```

The export drives the simulator with the `.zip` and replays every
observation through the `.onnx`; a mismatch above 1e-05 exits non-zero. Then
run it on the rover:

```bash
ros2 launch rl_bridge rl_bridge.launch.py \
    policy:=$HOME/helios_ws/src/rl_pkg/rl_sim/policies/tracker_v3.onnx speed_scale:=0.6
ros2 launch rl_supervisor rl_supervisor.launch.py   # goals on /mission/goal_pose
```

The full stack order is in [`launch_helios.md`](../../launch_helios.md).

## Related

| Package | Relation |
|---|---|
| [`low_level_control_pkg`](../low_level_control_pkg/README.md) | `autonomy_mux`, `twist_mux`, the e-stop and the collision monitor path |
| [`navigation_pkg`](../navigation_pkg/README.md) | `planner_server` for routes, Nav2 as the fallback, the velocity limits and footprint copied here |
| `mapping_localization_pkg` | AMCL for the `map` frame; exploration sends goals to `rl_supervisor` |
| `cosmos_pkg` | `cosmos_bridge` sends goals to `rl_supervisor` and imports `rl_bridge/poses.py` |
