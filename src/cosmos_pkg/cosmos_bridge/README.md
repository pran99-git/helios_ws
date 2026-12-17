# cosmos_bridge

The ROS side of `cosmos_pkg`. Takes a target as text or as a photo, asks the
Cosmos3-Edge reasoner where it is in the current camera frame, and publishes a
map goal a standoff short of it.

It never drives and never publishes transforms. Its goals go to
[`rl_supervisor`](../../rl_pkg/rl_supervisor/README.md), which picks the driver;
see the umbrella [README](../README.md).

## Architecture

```
  /cosmos/goal_image ──► describe (once) ──┐
  /cosmos/goal_text  ──────────────────────┴─► target
                          │   every decision_period (2 s)
  ZED RGB ─────────────► JPEG ──► reasoner_client.py ──HTTP──► cosmos_server
                                        │
                                  decision.py  schema check
                                        │
                     goto ◄─────────────┴─────────────► explore
                       │                                  │
  ZED depth ──► grounding.py                         decision only
  camera_info   grid -> pixel -> median depth
                -> optical-frame point
                       │
  TF ─────────► point in map, robot in map
                       │
                standoff_goal: 0.6 m short, facing the target
                       │
                       v
                /mission/goal_pose         /cosmos/decision (JSON, every tick)
                (to rl_supervisor)
```

## Files

| File | What | ROS? |
|---|---|---|
| `cosmos_bridge/cosmos_bridge_node.py` | Parameters, pub/sub, TF, message conversion | yes |
| `cosmos_bridge/decision.py` | Answer schema, prompt, parser | no |
| `cosmos_bridge/reasoner_client.py` | HTTP request and response | no |
| `cosmos_bridge/grounding.py` | Grid to pixel, depth sampling, back-projection, standoff, ray heading | no |
| `cosmos_bridge/exploration.py` | Frontier choice and the commitment to one frontier | no |
| `cosmos_bridge/mission.py` | The current target, and when it is reached | no |
| `cosmos_bridge/commands.py` | Typed or spoken words to a command; shared with `voice_bridge` | no |
| `cosmos_bridge/send_goal.py` | CLIs `send_goal` and `send_goal_image`: send until acknowledged | yes |
| `config/cosmos_bridge.yaml` | Every parameter, commented, with units | |
| `launch/cosmos_bridge.launch.py` | The node with its parameters | |

`Pose2D` comes from `rl_bridge.poses`, shared with the RL stack.

## Interfaces

| Topic | Type | Direction |
|---|---|---|
| `/cosmos/goal_text` | `std_msgs/String` | in; a target, "explore", "go home", or empty / a stop word to clear |
| `/cosmos/goal_image` | `sensor_msgs/CompressedImage` | in; JPEG or PNG photo of the target, becomes a text target |
| `/zed/zed_node/rgb/color/rect/image` | `sensor_msgs/Image` | in |
| `/zed/zed_node/depth/depth_registered` | `sensor_msgs/Image` | in, metres |
| `/zed/zed_node/rgb/color/rect/camera_info` | `sensor_msgs/CameraInfo` | in |
| `/mission/goal_pose` | `geometry_msgs/PoseStamped` | out, map frame, read by `rl_supervisor`; non-finite position = cleared |
| `/supervisor/status` | `std_msgs/String` | in, JSON; `reached` ends the mission, a failure drops the goal |
| `/cosmos/decision` | `std_msgs/String` | out, JSON per decision |
| `/exploration/frontiers` | `geometry_msgs/PoseArray` | in, from `frontier_detector` |
| `/exploration/frontier_edges` | `std_msgs/Float32MultiArray` | in, metres, same order as the poses |

A decision report:

```json
{"target": "the door", "command": "goto", "point": [770, 280],
 "latency_s": 0.81, "goal": [2.31, -0.42, -0.18], "note": "goal published"}
```

`note` says why no goal came out when one did not: target not in view, no
valid depth at the point, TF unavailable, already within the standoff, or the
reasoner failed. An "explore" or "go home" mission has no command and no
point, since the reasoner is not asked. While exploring it adds how the frontier was chosen.

Every report is also logged, so a finished run can be read back from
`~/.ros/log`.

## A mission: start, stop, arrive

| Event | What happens |
|---|---|
| "explore" | Drives to frontiers, widest first, without the reasoner. Ends in place once none is left for `explore_finish_delay`; places with no route are counted in the note |
| "go home", "go back to start" | Drives to where the rover stood when the bridge got its **first** goal. No reasoner and no sighting needed |
| Text or photo goal | The target is set, replacing any earlier one. "go to the fridge" becomes "the fridge" |
| Empty text, or text starting with a stop word ("stop", "please stop", "cancel", "wait") | Target cleared, goal cancelled; an answer still in flight is dropped |
| Target's goal reached, or target within the standoff, after **two agreeing sightings** | Target cleared; the rover stays put until the next goal |
| Target's goal reached after one sighting only | Treated as a false sighting; the search goes on |
| Target out of view after a sighting | Keeps driving to where it was last seen |
| Target in view but no valid depth (too far, or shiny) | Handled like out of view: last sighting if any, else the search goes on |
| One sighting far from a confirmed target | Ignored until a second one agrees |
| Nobody can drive to the target | Its position is ignored for `target_retry_time`; the search goes on |
| No route to a frontier | Another frontier at once |
| A frontier is reached | The search goes on |

Send goals with `send_goal`. It repeats the message until the bridge
acknowledges it in `/cosmos/decision`, and fails with `NOT CONFIRMED`
otherwise. `ros2 topic pub --once` can exit after reaching only another
subscriber, such as a bag recorder.

Home is a map position held in memory: restarting the bridge forgets it, and it
moves with the map if localization is lost. "Explore" starts with a clean list,
so places given up on earlier are tried again.

**Name an object, not an instruction or a room.** The verb is stripped because
it makes the reasoner claim things it cannot see. On 40 frames of a lab with no
fridge, kitchen or drawing room, sightings claimed:

| Target | With "go to" | Name only |
|---|---|---|
| the fridge | 4 | **0** |
| the kitchen | 6 | **1** |
| the drawing room | 9 | **0** |

## What closes the loop

The reasoner itself has no memory and gets no feedback: each request is one
camera frame and the target's name. The loop is closed around it, by this node:

```
 new frame every 2 s ──► reasoner ──► goal ──► supervisor ──► RL / Nav2 ──► rover moves
        ▲                               ▲           │                           │
        │                               └───────────┘                           │
        │                     reached / no route / gave up                      │
        └───────────────────────────────────────────────────────────────────────┘
```

## Image goals: a photo becomes a phrase

A photo on `/cosmos/goal_image` is described once by the reasoner, as a short
phrase with colour or material ("the blue recycling bin"). That phrase then
replaces the text target and goes through the normal text path.

```
  photo ──► reasoner: "name what this shows" ──► "the blue recycling bin"
                                                        │
                                       same as /cosmos/goal_text from here
```

Why describe first, measured on rover frames with reference crops from
another frame:

| Approach | Target present: point on it | Target absent: says explore |
|---|---|---|
| Photo and camera frame in one request | 4 / 14 | 21 / 24 |
| **Describe the photo, ground the phrase** | **10 / 14** | **23 / 24** |

Misses came from vague descriptions (a cardboard box described as "the brown
wooden crate"). In sim a cropped photo of the red crate became "the large
maroon cube on the white floor" and produced a goal on the first decision.

Send a file:

```bash
ros2 run cosmos_bridge send_goal_image photo.jpg
```

The phrase used appears in `/cosmos/decision` with the note
`goal image described`.

## Searching: exploring until the target is in view

While the target is out of view the bridge explores, and the moment a goto
answer grounds it switches to driving at the target.

```
   explore answer
        │
        ├─ target seen before ──► keep driving to where it was last seen
        │
        ├─ committed to a frontier, reachable, still there, under 60 s ──► keep it
        │
        ├─ ask: "which way should the rover look for <target>?" ──► point
        │        point ──► camera ray ──► map heading
        │
        ├─ frontier within 25 deg of that heading ──► go there
        ├─ otherwise the widest frontier ──────────► go there
        └─ no frontier left ──► stand down once: searched, not found
```

| Rule | Why |
|---|---|
| Goals are only ever frontiers from `frontier_detector` | The detector checks the rover fits; the reasoner's point can land on furniture |
| The reasoner's point is only a heading | Measured below: too weak to be a destination |
| Stay with a frontier until reached, gone or 60 s | Re-choosing every decision bounces between similar openings |
| A frontier given up on is skipped for 120 s | Otherwise the widest-frontier fallback picks the same stuck one again |

**Measured: the exploration hint is weak.** On 10 rover frames x 3 targets:

| Prompt variant | Result |
|---|---|
| Allowed to answer "none" | "none" 30 of 30 times |
| Point only | answered every time, but 26 of 30 points in the middle fifth of the image, and the same point for different targets |

In a corridor frame the point sat at the corridor's far end; in an open-lab
frame it sat on a chair under a desk. In the simulator it pointed at the image
centre every time, which matched no frontier, so the widest frontier was used.
`explore_hint: false` skips the question for an A/B comparison.

Verified in `sim_pkg` from an unmapped start, target "the red crate": the
rover explored frontiers for 14.7 m, then switched to goto and stopped 0.88 m
from the crate's centre.

| Known gap | Why |
|---|---|
| A finished map is not a searched room | Frontiers end when the laser has seen everything; the forward camera may not have looked everywhere |
| Exploration needs `slam_toolbox` in mapping mode | AMCL's fixed map has no frontiers |

## Design choices

| Choice | Reason |
|---|---|
| Thinking off | Six times slower with thinking on, no better on the rover's frames |
| Median depth over a window | The answered point can sit on an edge, and stereo depth has holes |
| Depth and TF at the frame's own timestamp | The answer describes the frame sent, not the scene a second later |
| Reasoner call in its own callback group | It blocks for about a second; sensor callbacks keep arriving |
| Standoff goal, facing the target | The point is ON the object; driving to it means driving into it |
| Image goals described into text | Matching photo to frame directly found the target far less often (table above) |

## Build

```bash
colcon build --packages-up-to cosmos_bridge --symlink-install   # also builds rl_bridge
```

## Test

```bash
cd src/cosmos_pkg/cosmos_bridge && python3 -m pytest -q test
```

No ROS context, no server and no GPU needed: the client is tested with the
transport stubbed out.

## Run

Needs the ZED, TF up to `map`, and the server running. See terminal 8 in
[`launch_helios.md`](../../../launch_helios.md).

```bash
ros2 launch cosmos_bridge cosmos_bridge.launch.py
ros2 run cosmos_bridge send_goal the door
ros2 run cosmos_bridge send_goal stop
ros2 topic echo /cosmos/decision
```
