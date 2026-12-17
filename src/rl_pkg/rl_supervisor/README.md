# rl_supervisor

Decides who drives toward a goal: the RL policy first, Nav2 when the policy
fails, and nobody when Nav2 fails too. It never publishes a velocity. It only
hands the goal to one controller at a time and takes it back.

Collision safety does **not** live here. The collision monitor
checks every command from either controller, including while this node is
switching between them. This node decides who should be trying.

---

## Where it sits

```
 any goal source ──► /mission/goal_pose   (cosmos_bridge, exploration, RViz, a script)
                            │
                            ▼
                      rl_supervisor ◄── /rl/status (rl_bridge, 1 Hz)
                     │               │
         /rl/goal_pose               navigate_to_pose (action)
                     ▼               ▼
                 rl_bridge         Nav2 bt_navigator
                     │               │
        /cmd_vel_rl (30)      /cmd_vel_smoothed (10)
                     └──► autonomy_mux ──► collision_monitor ──► twist_mux ──► /cmd_vel
```

A stood-down controller falls silent, and `autonomy_mux`'s 0.5 s timeout hands
the rover to the next input. With both silent nothing moves.

---

## The state machine

```
            goal, rl_bridge alive          goal, rl_bridge silent
   IDLE ───────────────────────► RL      ┌────────────────────► NAV2
                                 │       │                       │ ▲
                     RL fails    └───────┴──► NAV2               │ │ retry after
                                              │                  │ │ retry_period
                         reaches goal ◄───────┤   fails or stalls ▼ │
                              DONE            └──────────────► WAITING
                                                    attempt limit │
                                                                  ▼
                                                               STOPPED
```

| RL counts as failed when | Default |
|---|---|
| `rl_bridge` stops reporting on `/rl/status` | 3 s |
| A fault word (`scan stale`, `odometry stale`, `pose unavailable`, `no route`, `planner unavailable`, `non-finite command`) persists | 2 s |
| The straight-line distance to the goal shrinks by less than 0.3 m | in 15 s |

| Nav2 counts as failed when | Default |
|---|---|
| Its action ends in anything but success | at once |
| The distance shrinks by less than 0.3 m, even though Nav2 has not given up | in 30 s |

Nav2 gets the longer window because its own recoveries (spin, back up, wait)
pause progress on purpose. The stall check exists because Nav2 can hold a
goal forever beside a spot its goal checker never accepts.

**A failed controller is not trusted again for the same goal.** RL is offered
the next goal that is more than 1 m from the current one. A goal within 1 m
refines the mission in progress, which is how Cosmos's repeated goals for one
target arrive.

**Waiting is the default answer to "no route".** With `max_nav2_attempts: 0`
the supervisor asks Nav2 again every 10 s for as long as the goal stands. A
person blocking a narrow gap therefore means stop and wait, then go once they
move.

| Topic or action | Direction | Type | Meaning |
|---|---|---|---|
| `/mission/goal_pose` | in | `geometry_msgs/PoseStamped` | The goal; non-finite position cancels |
| `/rl/status` | in | `std_msgs/String` | `rl_bridge`'s health line |
| `/rl/goal_pose` | out | `geometry_msgs/PoseStamped` | Goal for the policy; non-finite stands it down |
| `navigate_to_pose` | out | `nav2_msgs/NavigateToPose` | Goal for Nav2 |
| `/supervisor/status` | out | `std_msgs/String` | JSON: `mode`, `reason`, `goal`, `reached`, `rl_status`, at 2 Hz |

---

## Upstream and downstream

| Package | Relation |
|---|---|
| `cosmos_bridge` | Publishes language, voice and photo goals on `/mission/goal_pose` |
| `exploration` (`mapping_localization_pkg`) | Publishes frontier goals and their cancels on `/mission/goal_pose` |
| `rl_bridge` | Receives `/rl/goal_pose`; reports health on `/rl/status` |
| `navigation_pkg` | Nav2 `bt_navigator` serves `navigate_to_pose` |
| `low_level_control_pkg` | `autonomy_mux` picks whichever controller is publishing |

---

## Files

| File | Role |
|---|---|
| `rl_supervisor/supervisor.py` | The state machine. No ROS imports |
| `rl_supervisor/rl_supervisor_node.py` | Thin node: topics, the Nav2 action, TF distance to goal |
| `config/rl_supervisor.yaml` | Every threshold, commented with units |
| `launch/rl_supervisor.launch.py` | Runs the node with its config |
| `test/test_supervisor.py` | Every transition, including stale Nav2 results after a cancel |

---

## Build and run

```bash
colcon build --packages-select rl_supervisor --symlink-install
ros2 launch rl_supervisor rl_supervisor.launch.py
```

It needs Nav2 (terminal 5), `rl_bridge` (terminal 7) and a `map` frame
(terminal 4) from [`launch_helios.md`](../../../launch_helios.md). Without
`rl_bridge` every goal goes straight to Nav2. `sim_pkg`'s
`stack.launch.py explore:=true` starts this node together with exploration.

```bash
ros2 topic pub --once /mission/goal_pose geometry_msgs/PoseStamped \
    '{header: {frame_id: map}, pose: {position: {x: 2.0, y: 1.0}, orientation: {w: 1.0}}}'
ros2 topic echo /supervisor/status
```

---

## Verified in `sim_pkg`

`stack.launch.py mapper:=amcl rl:=true` with this launch file beside it, goal
in the far room of the lab map:

| Step | Result |
|---|---|
| Goal published | RL driving within 1 s |
| `rl_bridge` killed after 15 s | Nav2 took the same goal 3 s later |
| Nav2 | Reached the goal |
| Goal inside a wall | Nav2 stalled beside it without failing; cancelled after 30 s, retried every 10 s |
| Cancel | Both controllers stood down |

| Known gap | Why |
|---|---|
| Progress is straight-line distance | A route that must first lead away from the goal can look like a stall; the 15 s window absorbs short detours |
| RL is not re-promoted mid-goal | Deliberate: a policy that failed once is not handed the same situation again |
