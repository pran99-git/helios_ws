# cosmos_pkg

Goal reasoning for Helios with NVIDIA's **Cosmos3-Edge**. Name a target in
words, by voice, or with a photo, and the reasoner finds it in the camera
image. The bridge turns that into a map goal short of the target. The RL
policy or Nav2 does the driving.

This is an umbrella directory. `cosmos_bridge` and `voice_bridge` are ROS
packages; the two servers run outside ROS, so their dependencies never meet
the ROS Python.

| Folder | What | ROS package? | Runs in |
|---|---|---|---|
| `cosmos/` | Upstream [nvidia/cosmos](https://github.com/nvidia/cosmos) at tag `Cosmos3`: docs and cookbooks (submodule, reference only) | no | |
| [`cosmos_server/`](cosmos_server/README.md) | The reasoner in vLLM behind an HTTP API | no | Docker |
| [`cosmos_bridge/`](cosmos_bridge/README.md) | Text or photo target in, map goal out | yes | ROS |
| [`voice_server/`](voice_server/README.md) | Speech-to-text (Whisper `base.en`) behind an HTTP API | no | own venv |
| [`voice_bridge/`](voice_bridge/README.md) | Push-to-talk: gamepad button and microphone in, text target out | yes | ROS |

## Architecture

```
  talk button + mic ──► voice_bridge ──HTTP──► voice_server (Whisper, :8001)
                             │ "rover, go to the door"
                             v
                    /cosmos/goal_text          /cosmos/goal_image (photo)
                             │                          │
                             └────────────┬─────────────┘
  ZED RGB + depth ───────────────────────►│
  TF map -> camera ──────────────────────►│
  /exploration/frontiers ────────────────►│
                                          v
                       ┌──────────────────────┐  HTTP, one JPEG   ┌──────────────────────┐
                       │  cosmos_bridge_node  │ ────────────────► │ cosmos_server (:8000)│
                       │  ROS, Python 3.12    │ ◄──────────────── │ vLLM + Cosmos3-Edge  │
                       └──────────┬───────────┘ {"command","point"}└──────────────────────┘
                                  │ point + depth -> map, minus standoff
                                  v
     /mission/goal_pose (map) ──► rl_supervisor ──► RL policy, else Nav2
     /cosmos/decision   (JSON report)
```

**The goal never reaches a controller directly.** It goes to
[`rl_supervisor`](../rl_pkg/rl_supervisor/README.md), and the layers below keep
it safe whichever controller drives:

| Layer | Job |
|---|---|
| [`rl_supervisor`](../rl_pkg/rl_supervisor/README.md) | RL policy first; Nav2 on the same goal when it fails; wait and retry when Nav2 fails |
| [`person_obstacles`](../perception_pkg/camera/person_obstacles/README.md) | People become costmap disks the planner routes around |
| `collision_monitor` ([navigation_pkg](../navigation_pkg/README.md)) | Stops any autonomous command before contact, and before a person's keep-out |

Without the supervisor running, goals go nowhere and nothing drives.

## What the reasoner is trusted with

Measured on frames from the rover's own camera:

| Question | Result | Used for |
|---|---|---|
| What does this goal photo show? | described target then found 10 of 14 | **yes**: image goals, via text |
| Where is this target? | point on the target 30 of 30 | **yes**: goal selection |
| Is the target in view at all? | correct on 35 of 36 absent targets | **yes**: goto vs explore |
| Which way to look for it? | centre-biased; sometimes on furniture | **only** to rank frontiers the classical detector found |
| Is a person in the path? | missed 3 of 6 | **never** |
| Is an obstacle within 1 m? | missed every close obstacle | **never** |

**The reasoner is never a safety input.** Safety is the job of the laser, ZED
depth, ZED person detection and the collision monitor. The reasoner only
picks where to go.

## Status

| Part | Status |
|---|---|
| Reasoner answers | Measured on recorded rover frames (table above) |
| Text goal with search from an unmapped start | Verified in `sim_pkg` |
| Typed goals on the rover | Reached the red chair, a filing cabinet, the trash cans, a person, a helmet and a corridor door on 17 Dec 2026, with the map built live by slam_toolbox ([videos](https://pran99-git.github.io/helios_ws/#goals)) |
| Voice commands | Untested with a real microphone |

## Build and run

| Step | Command | Once? |
|---|---|---|
| Reasoner weights (7.3 GB) and image (20 GB) | see [`cosmos_server`](cosmos_server/README.md#setup-once) | once |
| Build the ROS packages | `colcon build --packages-up-to cosmos_bridge voice_bridge --symlink-install` | once |
| Start the reasoner | `docker compose up -d` in `cosmos_server/`, ready in about 2.5 min | per run |
| Start the bridge | `ros2 launch cosmos_bridge cosmos_bridge.launch.py` | per run |
| Optional voice | venv and model per [`voice_server`](voice_server/README.md#setup-and-run), then the server and `ros2 launch voice_bridge voice_bridge.launch.py` | per run |

The full sequence with the rest of the stack is terminal 8 in
[`launch_helios.md`](../../launch_helios.md).
