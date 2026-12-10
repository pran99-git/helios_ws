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
          /mission/goal_pose (map frame) ──► rl_supervisor ──► RL policy, else Nav2
          /cosmos/decision   (JSON report)
```

**The goal never reaches a controller directly.** It goes to
[`rl_supervisor`](../rl_pkg/rl_supervisor/README.md), and the layers below keep
it safe whoever ends up driving:

| Layer | Job |
|---|---|
| `rl_supervisor` | RL policy first; Nav2 on the same goal when it fails; wait and retry when Nav2 fails |
| `person_obstacles` | People become costmap disks the planner routes around |
| `collision_monitor` on the final `/cmd_vel` | Stops any command before contact, and before a person's keep-out |

Without the supervisor running, goals go nowhere and nothing drives.

## What the reasoner is trusted with

Measured on 20 frames from the rover's own camera:

| Question | Result | Used for |
|---|---|---|
| Where is this target? | point on the target 30/30 | **yes**: goal selection |
| Is the target in view at all? | correct on 35 of 36 absent targets | **yes**: goto vs explore |
| Which way to look for it? | centre-biased; sometimes on furniture | **only** to rank frontiers the classical detector found |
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
