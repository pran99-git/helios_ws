# rl_bridge

The ROS side of `rl_pkg`. Runs the policy trained in `rl_sim` as the rover's
controller: it rebuilds the observation the policy was fitted to from live
sensors, runs the exported actor, and publishes a body twist.

The policy is the primary controller here and Nav2 is the fallback beneath
it, not a layer inside the loop. Nothing in this package hands a path to
`controller_server`.

## Architecture

```
  /scan  (1081 beams)  ─┐
  /odometry/filtered   ─┤                       ┌──────────────┐
  TF map -> base_link  ─┼──►  contract.py  ────►│ tracker.onnx │
  /rl/goal_pose ─► planner_server ─► route ─┘   │  73 -> 3     │
  (from rl_supervisor or a script)              │              │
                                     73 values  │  onnxruntime │
                                                └──────┬───────┘
                                      action in -1..1  │
                                                       v
                                    limits.py   scale + rate limit
                                                        │
                                                        v
                                                  /cmd_vel_rl
                                                   priority 30
     cmd_vel_rl      (30) ─┬─► autonomy_mux ─► collision_monitor ─► /cmd_vel_safe
     cmd_vel_smoothed(10) ─┘   (Nav2 is the fallback)                    │ (10)
     cmd_vel_estop  (250) ─┐                                             ▼
     cmd_vel_joy    (100) ─┴──────────────────────────────────────► twist_mux ─► /cmd_vel ─► roboclaw_driver
```

Priority 30 is the whole fallback mechanism. While this node publishes it
outranks Nav2; when it stops, `autonomy_mux` times its input out after 0.5 s and
Nav2 takes the rover back. The joystick and the e-stop both outrank it.

This node does not decide whether the policy is coping. That is
[`rl_supervisor`](../rl_supervisor/README.md)'s job: it reads `/rl/status` and
hands the goal to Nav2 when the policy faults, goes silent or stops making
progress.

## The contract, and why it is shared code

A policy is a function of exactly one vector in exactly one order. Feed it a
vector assembled differently and it does not fail, it returns a confident
twist answering a question nobody asked.

So `contract.py` and `limits.py` import no ROS and **the simulator imports
them from here**, through `rl_sim/envs/deploy.py`. Training and deployment
run the same assembly function, and there is no second copy to drift.

The route geometry the contract samples is shared the same way:

| Module | What | Also used by |
|---|---|---|
| `poses.py` | `Pose2D`, angle helpers | `rl_sim`, `cosmos_bridge` |
| `routes.py` | Route projection, arc sampling, carrot, distance left | `rl_sim` |

| Channel | Values | Content | Normalised by |
|---|---|---|---|
| 0 to 59 | 60 | Scan, 1.0 is open space | `max_range` 10.0 m |
| 60 to 65 | 6 | Route carrots at 0.5 / 1.5 / 3.0 m, body frame | each by its own lookahead |
| 66 | 1 | Route left to run | 14 m, fixed, so it reads the same in any map; 1.0 at 14 m or more |
| 67 to 69 | 3 | Commanded twist, the node's own last output | `max_velocity` |
| 70 to 72 | 3 | Measured twist, from the EKF | `max_velocity` |

The gap between channels 67 to 69 and 70 to 72 is slip, load and latency. A
policy that cannot see it cannot compensate for it.

### Scan handling

The real `/scan` is 1081 beams; the policy takes 60. Three steps, in this
order:

| Step | What it does | Why the order matters |
|---|---|---|
| `clean` | No-return (65.533), NaN and sub-minimum values become 10.0 | The minimum of a bin holding a NaN is not a distance |
| `sector` | Keeps the central 270 degrees | A wider driver would otherwise be rebinned into wrong bearings |
| `downsample` | Min-pool to 60 beams | A mean would average a narrow obstacle away against the space beside it |

### Yaw-feedback blinding

`blind_yaw_feedback` zeroes channels 69 and 72 before inference, and is **on
by default**. The policy's learned response to its own yaw rate is a D-term
through the loop's lag, which sustains a limit cycle at about 1.7 Hz.

| tracker_v1, lab map | wz sign reversals/s | success |
|---|---|---|
| All channels live | 3.83 | 10/10 |
| Channels 69, 72 blinded | 2.43 | 10/10 |

## Interfaces

| Direction | Topic | Type |
|---|---|---|
| in | `/scan` | `sensor_msgs/LaserScan` |
| in | `/odometry/filtered` | `nav_msgs/Odometry` |
| in | `/rl/goal_pose` | `geometry_msgs/PoseStamped` |
| out | `/cmd_vel_rl` | `geometry_msgs/Twist` |
| out | `/rl/status` | `std_msgs/String`, 1 Hz |
| out | `/rl/route` | `nav_msgs/Path` |
| action | `compute_path_to_pose` | `nav2_msgs/ComputePathToPose` |

A non-finite goal position means "stand down".

### Parameters worth knowing

Full list with units in `config/rl_bridge.yaml`.

| Parameter | Default | Note |
|---|---|---|
| `policy` | none | Path to an exported `.onnx`. Required. |
| `control_rate` | 20.83 Hz | The simulator's 48 ms period. Changing it changes what channels 67 to 69 mean. |
| `speed_scale` | 1.0 | Leash on the published twist. Scales output only, so the difference appears as slip in the measured channel. The yaw part of that slip lands in a blinded channel, so only policies trained with `env.speed_scale` expect it. |
| `blind_yaw_feedback` | true | See above. |
| `sensor_timeout` | 0.30 s | Older than this holds the rover instead of driving on it. |
| `depth` (launch arg) | true | Starts `pointcloud_to_laserscan` and fuses the ZED into the policy's scan, which is what it trained on. `false` runs laser-only. |
| `planner_retry_min` | 0.2 s | Wait after a refused route, doubling each failure. Zero disables the backoff. |
| `planner_retry_max` | 2.0 s | Ceiling on that wait, matching nav2's `max_planning_time`. |
| `depth_scan_topic` | empty | See the gap below. |

### When it holds the rover

With a goal active and an input unusable, the node publishes zeros rather
than going quiet, because going quiet would hand a moving rover to whatever
Nav2 last wanted. With no goal it publishes nothing at all, leaving the rest
of the stack untouched.

| State | Published |
|---|---|
| No goal | nothing (one zero on the way out) |
| Scan or odometry stale, no TF, no route | zeros |
| Goal reached | one zero, then nothing |
| Driving | the policy's twist |

Every number entering the observation is checked for finiteness, because this
input outranks Nav2 in twist_mux and only the joystick and the e-stop sit above
it. `clean` guards the scan; `finite` guards the pose, the measured twist, the
route and the command itself.

| Non-finite input | Effect |
|---|---|
| Odometry twist | left to go stale, so the staleness check holds the rover |
| TF pose | treated as no TF, so the rover holds |
| Any route pose | route refused, and the planner backoff applies |
| Goal position | the stand-down sentinel, so the node drops the goal |
| The policy's own command | logged as an error and the rover holds |

### Asking the planner

A route is requested when a goal arrives, every `replan_period` (1 s), and
early when the rover is more than `route_deviation` (1 m) off the route.

| Case | What the node does |
|---|---|
| Planner answers for a goal that has since been replaced or cancelled | Ignores the answer and asks for the current goal |
| A request goes unanswered past `planner_timeout` (5 s) | Treats it as lost and sends a new one |
| Route refused, empty, or holding a non-finite pose | Retries on a doubling wait, not on every tick |

The retry wait settles at one request every 2 s:

```
failure   1     2     3     4     5+
wait    0.2s  0.4s  0.8s  1.6s  2.0s   (capped at planner_retry_max)
```

A success clears the wait, so an ordinary `replan_period` replan is never
gated. The arithmetic lives in `retry.py`, which imports no ROS.

## The depth channel

The policy's 60 scan beams are a **fusion** of the laser and the ZED's depth,
because Nav2's local costmap fuses both. The laser plane sits at 0.196 m and
misses anything shorter, so laser-only leaves the rover blind to exactly the
class of obstacle the camera exists to catch.

```
/zed/zed_node/point_cloud/cloud_registered   PointCloud2, 10 Hz, REDUCED
        |
        +--> nav2 local costmap           already subscribing, unchanged
        |
        +--> pointcloud_to_laserscan      config/depth_scan.yaml
                  /zed/scan               LaserScan, +/-135 deg
                        |
                  _reduce -> clean -> sector -> downsample -> 60 beams
                        |
                  fuse(laser, depth)      nearer wins
```

Two things in `depth_scan.yaml` are contracts rather than preferences, and
both fail silently if changed:

| Setting | Why it cannot move |
|---|---|
| `angle_min`/`angle_max` at ±135° | The reduction rebins whatever arrives across all 60 beams. Publishing only the camera's 110 deg would stretch every bearing by 2.45x, with no error |
| `use_inf: true` | An empty bearing must arrive as `inf`, which `clean` maps to `max_range`. With `false` it arrives as `range_max + 1`, which survives `clean` and normalises to 1.1 on a channel trained only on [0, 1] |

The bridge subscribes BEST_EFFORT, because `pointcloud_to_laserscan` publishes
sensor-data QoS and a RELIABLE reader never matches a BEST_EFFORT writer. That
mismatch produces no error: the subscription simply never fires.

`/rl/status` reports the **fused** clearance plus one of `depth live`,
`depth stale` or `depth off`, so a converter that is not publishing is visible
rather than indistinguishable from laser-only.

## Deployment pipeline

```
  <policy>.zip ──► export_onnx.py ──► <policy>.onnx ──► rl_bridge_node
   (SB3, 2 MB)        parity check        (345 kB)           0.05 ms/call
```

1. **Export and verify**, on the training side:

   ```bash
   cd ../rl_sim
   env -u PYTHONPATH ../../../.venvs/rl_train/bin/python \
       tools/export_onnx.py policies/<policy>.zip
   ```

   It exports the actor alone, then drives the simulator with the original
   `.zip` and replays every observation through the exported file. Measured
   agreement for tracker_v3: 3e-07 on `cluttered`, 4e-07 on the lab map,
   against a 1e-05 tolerance. A failure here exits non-zero and says not to deploy.

2. **Bench check** before the wheels turn. Run the stack, then watch
   `/rl/status` and `/cmd_vel_rl` with the rover on a stand.

3. **First live runs** with the joystick in hand as the deadman and
   `speed_scale` below 1.0.

## Known gaps

| Gap | Effect | Status |
|---|---|---|
| Depth never run live | The fused path is wired and verified against a synthetic cloud, but has never seen the real ZED. | Launch with `depth:=false` to fall back to laser-only |
| Obstacle avoidance unproven | tracker_v3 follows the planner's collision-free route; its use of the scan is untested | Keep `rl_supervisor` and the collision monitor behind it |
| Yaw swing | tracker_v3 passes the reversal gate in sim but its yaw RMS is above the 0.14 rad/s amplitude gate at full speed | Run at `speed_scale:=0.6` |
| Replanning untrained | tracker_v3 trained on one route per episode; here a route arrives every second. In sim with replanning on it scores the same | Train with `env.replan_period` set |
| Long-route parking | On long routes with clutter close by, tracker_v3 can stop with its forward output clipped at standstill and not restart | `rl_supervisor` hands the goal to Nav2 after 15 s without progress |
| It cannot see an override | While the joystick or e-stop holds the mux, this node keeps publishing and its commanded-twist channel claims a twist the wheels never got. The policy reads that as total slip, and resumes from a command the rover is not at | Open |
| No scan floor | Nothing demotes to Nav2 because an obstacle is close | The collision monitor still slows and stops every command |

## Build

`onnxruntime` has no apt package or rosdep key on Ubuntu 24.04, so it is a
pip install rather than a `package.xml` dependency.

```bash
pip install --user --break-system-packages onnxruntime

cd ~/helios_ws
colcon build --packages-select rl_bridge --symlink-install
source install/setup.bash
```

## Run

Deploy `tracker_v3.onnx`. The older policies in
[`rl_sim/policies/`](../rl_sim/policies/README.md) were trained in a different
velocity envelope and must not be deployed.

Needs, in order: `roboclaw_driver`, `sensor_fusion` bringup, AMCL
localization, and `navigation_pkg` for `planner_server`. Full sequence in
[`launch_helios.md`](../../../launch_helios.md).

```bash
ros2 launch rl_bridge rl_bridge.launch.py \
    policy:=$HOME/helios_ws/src/rl_pkg/rl_sim/policies/tracker_v3.onnx \
    speed_scale:=0.6

# then send a goal, NOT to /goal_pose (or use rl_supervisor's /mission/goal_pose)
ros2 topic pub --once /rl/goal_pose geometry_msgs/PoseStamped \
    '{header: {frame_id: map}, pose: {position: {x: 2.0, y: 1.0}, orientation: {w: 1.0}}}'
```

Do not send goals to Nav2's `bt_navigator` at the same time. Both would
drive. With `rl_supervisor` running, send goals to `/mission/goal_pose` only;
a goal sent here bypasses it.

## Related

| Package | Relationship |
|---|---|
| `rl_sim` | Trains the policy, and imports `contract.py`, `limits.py`, `poses.py`, `routes.py` and `policy.py` from here |
| `cosmos_bridge` | Imports `poses.py` from here |
| `rl_supervisor` | Sends goals on `/rl/goal_pose`, reads `/rl/status` |
| `navigation_pkg` | `planner_server` for routes, and MPPI as the fallback |
| `low_level_control_pkg` | `twist_mux` priorities and the e-stop above this node |
