# cosmos_pkg

Goal reasoning for Helios with NVIDIA's **Cosmos3-Edge**. Name a target in
words, and the reasoner finds it in the camera image. The bridge turns that
into a map goal short of the target. The classical stack and the RL policy do
the driving.

This is an umbrella directory, like `rl_pkg`. Only `cosmos_bridge` is a ROS
package.

| Folder | What | ROS package? |
|---|---|---|
| `cosmos/` | Upstream [nvidia/cosmos](https://github.com/nvidia/cosmos) at tag `Cosmos3`: docs and cookbooks (submodule) | no |
| `cosmos_server/` | The reasoner in vLLM, in Docker, behind an HTTP API | no |
| `cosmos_bridge/` | The ROS adapter: text target in, map goal out | yes |

## Architecture

```
  /cosmos/goal_text  ("the door")
          │
  ZED RGB + depth ──┤
  TF map -> camera  │
                    v
       ┌──────────────────────┐   HTTP, one JPEG out    ┌────────────────────────┐
       │  cosmos_bridge_node  │ ──────────────────────► │ cosmos_server (Docker) │
       │  ROS, Python 3.12    │ ◄────────────────────── │ vLLM + Cosmos3-Edge    │
       └──────────┬───────────┘  {"command","point"}    └────────────────────────┘
                  │ point + depth -> map, minus standoff
                  v
          /cosmos/goal_pose  (map frame)   ──X──►  /rl/goal_pose   not wired yet
          /cosmos/decision   (JSON report)
```

**The goal is not wired to any controller yet.** Connecting it to the RL
policy waits on two pieces that do not exist:

| Missing piece | Why it comes first |
|---|---|
| `collision_monitor` on the final `/cmd_vel` | the only layer that stops the rover whoever drives |
| A supervisor | demotes a failing RL policy to Nav2, and stops when both fail |

## What the reasoner is trusted with

Measured on 20 frames from the rover's own camera:

| Question | Result | Used for |
|---|---|---|
| Where is this target? | point on the target 30/30 | **yes**: goal selection |
| Is the target in view at all? | correct on 35 of 36 absent targets | **yes**: goto vs explore |
| Is a person in the path? | missed 3 of 6 | **never** |
| Is an obstacle within 1 m? | missed every close obstacle | **never** |

Safety is the job of the laser, ZED depth, ZED person detection and the
collision monitor. The reasoner only picks where to go.

## Bring-up order

1. Weights, once: `cosmos_server/download_model.sh` (7.3 GB).
2. Server: `docker compose up -d` in `cosmos_server/`, ready in about 2.5 min.
3. Bridge: `ros2 launch cosmos_bridge cosmos_bridge.launch.py`.

Details: [`cosmos_server`](cosmos_server/README.md),
[`cosmos_bridge`](cosmos_bridge/README.md), and terminal 9 in
[`launch_helios.md`](../../launch_helios.md).
