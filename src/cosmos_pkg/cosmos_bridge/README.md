# cosmos_bridge

The ROS side of `cosmos_pkg`. Takes a target as text or as a photo, asks the
Cosmos3-Edge reasoner where it is in the current camera frame, and publishes a
map goal a standoff short of it. While the target is out of view it explores
frontiers until it is.

It never drives and never publishes transforms. Its goals go to
[`rl_supervisor`](../../rl_pkg/rl_supervisor/README.md), which picks the driver;
see the umbrella [README](../README.md).

| Upstream | Downstream |
|---|---|
| ZED RGB, depth, camera_info; TF `map` to camera | `rl_supervisor` (reads `/mission/goal_pose`) |
| [`cosmos_server`](../cosmos_server/README.md) over HTTP | anyone reading `/cosmos/decision` |
| `/cosmos/goal_text` from `send_goal` or [`voice_bridge`](../voice_bridge/README.md) | |
| `frontier_detector` (`mapping_localization_pkg`), `/supervisor/status` | |

## Architecture

```
  /cosmos/goal_image ──► describe (once) ──┐
  /cosmos/goal_text  ──► commands.py ──────┴─► mission: target, explore or home
                          │   every decision_period (2 s)
  ZED RGB ──► JPEG ──► reasoner_client.py ──HTTP──► cosmos_server
                                │
                          decision.py  schema check
                                │
              goto ◄────────────┴────────────► explore (target not in view)
                │                                  │
  ZED depth ──► grounding.py                       │
  camera_info   grid -> pixel -> median depth      │
                -> optical-frame point             │
                │                                  │
                ├── no valid depth ───────────────►│
                v                                  v
  TF ──► point in map, robot in map         last sighting, if any; else
                │                           exploration.py: hinted or
         standoff_goal: 0.6 m short,        widest frontier
         facing the target                         │
                │                                  │
                └───────────────┬──────────────────┘
                                v
                       /mission/goal_pose          /cosmos/decision (JSON)
                       (to rl_supervisor)
```

## Files

| File | What | ROS? |
|---|---|---|
| `cosmos_bridge/cosmos_bridge_node.py` | Parameters, pub/sub, TF, message conversion | yes |
| `cosmos_bridge/decision.py` | Answer schemas, prompts, parsers | no |
| `cosmos_bridge/reasoner_client.py` | HTTP request and response | no |
| `cosmos_bridge/grounding.py` | Grid to pixel, depth sampling, back-projection, standoff, ray heading | no |
| `cosmos_bridge/exploration.py` | Frontier choice and the commitment to one frontier | no |
| `cosmos_bridge/mission.py` | The current target, its sightings, and when it is reached | no |
| `cosmos_bridge/memory.py` | Confirmed objects per saved map, on disk; the localized check; which named objects to keep | no |
| `cosmos_bridge/survey.py` | Spots to visit on a saved map, where "explore" has no frontiers | no |
| `cosmos_bridge/commands.py` | Typed or spoken words to a command; shared with `voice_bridge` | no |
| `cosmos_bridge/send_goal.py` | CLIs `send_goal` and `send_goal_image`: send until acknowledged | yes |
| `config/cosmos_bridge.yaml` | Every parameter, commented, with units | |
| `launch/cosmos_bridge.launch.py` | The node with its parameters (`params_file`, `memory_file` and `localization_pose_topic` overrides) | |

`Pose2D` and the angle helpers come from `rl_bridge.poses`, shared with the RL stack.

## Interfaces

| Topic | Type | Direction |
|---|---|---|
| `/cosmos/goal_text` | `std_msgs/String` | in; a target or a command (below) |
| `/cosmos/goal_image` | `sensor_msgs/CompressedImage` | in; JPEG or PNG photo of the target, becomes a text target |
| `/zed/zed_node/rgb/color/rect/image` | `sensor_msgs/Image` | in |
| `/zed/zed_node/depth/depth_registered` | `sensor_msgs/Image` | in, metres |
| `/zed/zed_node/rgb/color/rect/camera_info` | `sensor_msgs/CameraInfo` | in |
| `/supervisor/status` | `std_msgs/String` | in, JSON; `reached` ends the mission, `waiting`/`stopped` drops the goal |
| `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | in; whether the pose is certain enough for memory |
| `/map` | `nav_msgs/OccupancyGrid` | in, latched; survey spots on a saved map |
| `/exploration/frontiers` | `geometry_msgs/PoseArray` | in, from `frontier_detector` |
| `/exploration/frontier_edges` | `std_msgs/Float32MultiArray` | in, metres, same order as the poses |
| `/mission/goal_pose` | `geometry_msgs/PoseStamped` | out, map frame; non-finite position = cleared |
| `/cosmos/decision` | `std_msgs/String` | out, JSON per decision, also logged |
| `/cosmos/thoughts` | `std_msgs/String` | out, JSON: Cosmos's thinking and answer per target, and each recall ranking |
| `spin`, `drive_on_heading` | `nav2_msgs` actions | client; voice moves, run by Nav2's behavior_server |

A decision report:

```json
{"target": "the door", "command": "goto", "point": [770, 280],
 "latency_s": 0.81, "goal": [2.31, -0.42, -0.18], "note": "goal published"}
```

`note` says why no goal came out when one did not:

| Note | Meaning |
|---|---|
| `camera input missing or stale` | No frame yet, or the colour or depth image is older than `sensor_timeout` (0.5 s); no decision |
| `target not in view` | The reasoner says it is absent; the search goes on |
| `no valid depth at the target` | Seen, but too far or shiny; handled like out of view |
| `tf: ...` | No transform at the frame's timestamp |
| `already within standoff of the target` | Close enough already |
| `reasoner: ...` | Server down, timed out, or the answer failed the schema |

"explore" and "go home" missions have no `command` and no `point`: the
reasoner is not asked.

## Commands

`commands.py` reads `/cosmos/goal_text`; `voice_bridge` uses the same parser.
Leading address words ("rover", "hey rover", "ok", "okay", "please") are
dropped first, so "okay, stop" is a stop.

| Kind | Starts with | Example | Result |
|---|---|---|---|
| stop | stop, halt, hold, wait, pause, cancel, abort, stand down, never mind, freeze, don't move; or just "top"; or empty text | "cancel that" | target cleared, goal cancelled |
| explore | explore | "explore the room" | mapping: frontiers, widest first. Saved map (`--map`): survey that fills memory |
| home | go, come, head, drive or return (+ back, to) + home or start; whole sentence | "go back to start" | drive to where the rover stood at start-up |
| turn | take a / turn / go + left or right (+ slightly); rotate, spin, rotate 360; turn around | "take a left" | turn on the spot: 90 deg, 30 deg if "slightly", 360 or 180 deg |
| drive | go back, back up, reverse, go forward (+ a bit) | "back up a bit" | 0.30 m, or 0.15 m with "a bit" |
| goto | go, go to, go and find, go and look for, (go) stand next to, find, look for, ... | "go and find the trash can" | target `the trash can`; "it" means the current target |
| anything else | | "the door" | ignored: the mission carries on and nothing is remembered |

Several instructions in one message are split at commas and "then"; the last
one wins, so "go to the shredder, go stand next to it" targets the shredder.
`send_goal` adds "go to" to a bare name, so `send_goal the door` still works.

**Moves pause a mission.** The goal is cancelled, Nav2's `spin` or
`drive_on_heading` runs it (`cmd_vel_nav`, so the collision monitor still
checks it), then the same goal is sent again. With something inside the
monitor's 0.25 m box the move is refused like any other autonomy: that is
joystick work. When the supervisor gives up (`waiting` or `stopped`) the
decision says "rover needs help" and suggests a move.

Stopping is matched generously and going strictly: a missed stop costs a
repeat, a wrong goal sends the rover somewhere nobody asked for. "top" is a
stop because Whisper hears a lone "stop" that way. Directions ("go to the
left") are never targets.

**Name an object, not an instruction or a room.** The verb is stripped because
it makes the reasoner claim things it cannot see. On 40 frames of a lab with
no fridge, kitchen or drawing room, sightings claimed:

| Target | With "go to" | Name only |
|---|---|---|
| the fridge | 4 | **0** |
| the kitchen | 6 | **1** |
| the drawing room | 9 | **0** |

## A mission: start, stop, arrive

| Event | What happens |
|---|---|
| New text or photo goal | Replaces any earlier one; an answer still in flight is dropped |
| Target reached (supervisor `reached`, or within the standoff) after **two agreeing sightings** | Target cleared; the rover stays put |
| Target reached after one sighting (or from memory) only | The camera gets `arrival_looks` (3) decisions; seen again confirms, else the search goes on |
| Target out of view, or no valid depth, after a sighting | Keeps driving to where it was last seen |
| Target out of view, or no valid depth, never seen | Explores (below) |
| One sighting far from a confirmed target | Ignored until a second one agrees |
| Supervisor gives up on the target (`waiting` or `stopped`) | That position is ignored for `target_retry_time` (120 s); the search goes on |
| "explore" | Frontiers, widest first. Ends in place once none is left for `explore_finish_delay` (10 s); the note counts places given up on |
| "go home" | Drives home; no reasoner and no sighting needed. Without a home yet, the mission is cleared |

Home is the map pose where the bridge started, set once the map transform
exists: restarting the bridge moves it to wherever the rover stands then. "explore" starts with a clean list, so places given up on earlier are
tried again.

## Image goals: a photo becomes a phrase

A photo on `/cosmos/goal_image` is described once by the reasoner, on the next
tick, as a short phrase with colour or material ("the blue recycling bin").
That phrase replaces the target and goes through the text path. The phrase
appears in `/cosmos/decision` with the note `goal image described`.

Measured on rover frames with reference crops from another frame:

| Approach | Target present: point on it | Target absent: says explore |
|---|---|---|
| Photo and camera frame in one request | 4 / 14 | 21 / 24 |
| **Describe the photo, ground the phrase** | **10 / 14** | **23 / 24** |

Misses came from vague descriptions (a cardboard box described as "the brown
wooden crate").

## Searching: exploring until the target is in view

```
   target not in view (or no valid depth)
        │
        ├─ target seen before ──► keep driving to where it was last seen
        │
        ├─ in memory, and localized ──► drive to the remembered spot
        │
        ├─ recall: Cosmos ranks the remembered places (objects and captioned views)
        │          for the target, text only ──► drive to the best untried one
        │
        ├─ saved map, memory spent ──► tour the survey spots until seen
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
| The reasoner's point is only a heading | Too weak to be a destination (below) |
| Stay with a frontier until reached, gone or 60 s | Re-choosing every decision bounces between similar openings |
| A frontier given up on is skipped for 120 s | Otherwise the widest-frontier fallback picks the same stuck one again |

**The exploration hint is weak.** On 10 rover frames x 3 targets, 26 of 30
points sat in the middle fifth of the image, often the same point for
different targets. Allowed to answer "none", it always did.
`explore_hint: false` skips the question for an A/B comparison.

Verified in `sim_pkg` from an unmapped start, target "the red crate": the
rover explored frontiers for 14.7 m, then switched to goto and stopped 0.88 m
from the crate's centre.

| Known gap | Why |
|---|---|
| A finished map is not a searched room | Frontiers end when the laser has seen everything; the forward camera may not have looked everywhere |
| Exploration needs `slam_toolbox` in mapping mode | AMCL's fixed map has no frontiers |

## Memory: objects seen on earlier runs

On a saved map (`./launch.sh --map NAME`) the bridge keeps a file of
confirmed objects beside the map, `slam_toolbox_NAME.objects.json`. A goal
for an object in it drives to the remembered spot even after a restart.

```
 confirmed (2 sightings) ──► saved, if localized ──► objects.json
                                                         │
 "go to the fridge", not in view, localized ◄────────────┘
        └─► goal at the remembered spot ──► camera confirms ──► arrived
                                       └──► 3 looks, not seen ──► entry deleted, search
```

| Rule | Why |
|---|---|
| Saved and used only after 5 `/amcl_pose` updates in a row under 0.25 m and 0.15 rad | AMCL's start-up pose is seeded tight, and it updates only after ~0.1 m of motion; a run of updates means the laser agrees |
| A remembered spot counts as one sighting | Arrival still needs the camera to see it |
| "My fridge", "the fridge" and "fridge" are one entry; the newest wins | Spoken goals vary |
| Off when `memory_file` is empty, the default | Positions only mean something on the map they were saved on |

### Filling memory: "explore" on a saved map is a survey

A saved map has no frontiers, so on `--map` runs "explore" tours it instead
(`survey.py`), and every decision asks Cosmos to name the objects it sees:

```
 "explore" ──► spots 1.5 m apart over the free space the rover can reach
                 │   (0.5 m from walls; nearest spot next; 60 s each at most)
                 ▼
 each decision: "list up to 3 objects that are clearly visible"
                 │   named in Cosmos's own words, with a point each
                 ▼
 point + depth ──► map position ──► 2 looks within 1.5 m, localized ──► saved
```

| Rule | Why |
|---|---|
| People, walls, floors, lights and windows are never saved (by the name's last word) | People move; the rest are everywhere and useless as goals |
| Names over 4 words are dropped | Those are descriptions, not objects |
| A goal finds an entry with the same last word if no exact match, newest first | "document shredder" finds "paper shredder" |
| An item is saved on its second agreeing look | One look can be a false sighting |
| Spots the rover cannot reach are skipped after the supervisor gives up | Same as frontiers |

| Known gap | Why |
|---|---|
| Two objects of one kind (two chairs) overwrite each other | One entry per name |
| A wrong name (a box called "trash can") is saved like a right one | Only the camera check on arrival catches it |
| Corners narrower than 1 m between walls get no spot | Spots keep 0.5 m clearance |
| 3 survey spots in a row with no route end the survey with "rover needs help" | Usually a wrong map pose: fix it in RViz, then 'go back'. Nothing is saved after a no-route until a spot is reached |

### Captions and recall: guessing where an unseen goal is

Every scan also asks for one sentence about the whole scene. The memory file
keeps those captions as views beside the objects:

```
 {"objects": {"fridge": [x, y, stamp]},
  "views":   [[x, y, yaw, stamp, "a kitchen with a sink and a stove"]]}
```

```
 "find where i can wash the dishes", no exact name in memory
        └─► one text-only call: "rank the 3 places most likely to have it"
               └─► drive to the best, then the next; each one tried once per goal
 first sighting ──► one yes/no call on that frame: "is this the target?"
               └─► no: forget the sighting and keep searching
```

| Rule | Why |
|---|---|
| A view within 0.75 m and 45 deg of a stored one replaces it; 60 views at most | Keeps the file small and the ranking prompt short |
| One ranking per goal, top 3 | Re-ranking every decision hops between places; a single pick was right less often |
| Goals snap to the nearest spot with 0.35 m of room, within 1 m | A remembered spot in a corner has no valid path |
| Vague words ("somewhere", "something") are never saved as names | A goal phrase confirmed by mistake would pollute memory |
| `recall_thinking` off by default | With thinking, one ranking took over 100 s on the Orin |

### Without a saved map: memory on the go

While mapping, "explore" follows frontiers and still scans and captions every
decision, so objects and views are saved as the map grows. `./launch.sh`
without `--map` does this: `memory_file` is a fresh `live_<time>.objects.json`
and `localization_pose_topic` is slam_toolbox's `/pose`. Positions stay valid
only for that map.

## Thinking: what Cosmos says about a goal

The decision loop runs with thinking off (fast, fixed JSON). For people to
read, each new target also gets one slow request with thinking on, in its own
callback, and the result goes to `/cosmos/thoughts`:

```
ros2 topic echo /cosmos/thoughts --field data
{"target": "the shredder", "latency": 9.4, "thinking": "...", "answer": "..."}
```

The rover never acts on it. `explain: false` turns it off.

## Design choices

| Choice | Reason |
|---|---|
| Thinking off | Six times slower with thinking on, no better on the rover's frames |
| Colour and depth must both be fresher than `sensor_timeout` | The pixel picked in colour is projected with the depth image |
| Median depth over a window | The answered point can sit on an edge, and stereo depth has holes |
| Depth and TF at the frame's own timestamp | The answer describes the frame sent, not the scene a second later |
| Reasoner call in its own callback group | It blocks for about a second; sensor callbacks keep arriving |
| Standoff goal, facing the target | The point is ON the object; driving to it means driving into it |
| `send_goal` instead of `ros2 topic pub --once` | It repeats until `/cosmos/decision` acknowledges, else prints `NOT CONFIRMED`; `pub --once` can exit after reaching only a bag recorder |

## Build and test

```bash
colcon build --packages-up-to cosmos_bridge --symlink-install   # also builds rl_bridge
cd src/cosmos_pkg/cosmos_bridge && python3 -m pytest -q test
```

The tests need no ROS context, server or GPU: the client is tested with the
transport stubbed out, and `test/conftest.py` puts `rl_bridge` on the path.

## Run

Needs the ZED, TF up to `map`, [`cosmos_server`](../cosmos_server/README.md)
running, and `rl_supervisor` for anything to drive. For searching, also
`ros2 launch mapping_localization_pkg exploration.launch.py selector:=false`
(the frontier detector without its own goal selector). See terminal 8 in
[`launch_helios.md`](../../../launch_helios.md).

```bash
ros2 launch cosmos_bridge cosmos_bridge.launch.py
ros2 run cosmos_bridge send_goal the door
ros2 run cosmos_bridge send_goal_image photo.jpg
ros2 run cosmos_bridge send_goal explore
ros2 run cosmos_bridge send_goal go home
ros2 run cosmos_bridge send_goal stop
ros2 topic echo /cosmos/decision
```
