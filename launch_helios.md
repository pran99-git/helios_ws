# Launching Helios

The end-to-end runbook: every step to take the rover from powered-off to
mapping to autonomy, in order, with what to check at each stage.

This is the operational document. For *why* any of it works the way it does,
read [the root README](README.md) and the package READMEs it links to.

---

## The short version

Four terminals to map, five to navigate, seven to explore on its own, eight to
drive with the RL policy. Order matters for the first one, and each terminal
needs everything below it already running.

```bash
source ~/helios_ws/install/setup.bash        # in EVERY terminal

ros2 launch low_level_control_pkg roboclaw_driver.launch.py   # 1. motors
ros2 launch sensor_fusion bringup.launch.py                   # 2. sensors + EKF
ros2 launch low_level_control_pkg joy_teleop.launch.py        # 3. joystick
ros2 launch mapping_localization_pkg slam_toolbox.launch.py   # 4. a mapper
ros2 launch navigation_pkg navigation.launch.py               # 5. autonomy
```

Four optional terminals sit on top of that: **6** runs the VLA policy instead
of the global planner, **7** explores an unknown space with no goals from you,
**8** drives with the RL policy instead of Nav2's controller, with an optional
supervisor that falls back to Nav2, and **9** has Cosmos3-Edge turn a named
target into a goal for that supervisor.

Hold the **right shoulder button (R)** on the gamepad to drive. Everything below is the
detail: what to check first, what each terminal actually starts, and what to do
when one of them does not come up.

---

## Without the rover: simulation

[`sim_pkg`](src/sim_pkg/README.md) replaces terminals 1 and 2 with Gazebo and
runs every other layer unchanged. Use **domain 26**, never 25, so nothing
reaches the real rover:

```bash
source ~/helios_ws/install/setup.bash                            # in EVERY terminal
export ROS_DOMAIN_ID=26 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST  # in EVERY terminal

ros2 launch sim_pkg sim.launch.py                    # 1+2. world, robot, sensors, EKF
ros2 launch sim_pkg stack.launch.py rviz:=true       # 4+5. slam_toolbox + Nav2
```

| To test | Second command |
|---|---|
| RL on a known map | `stack.launch.py mapper:=amcl rl:=true` |
| RL in an unknown room | `stack.launch.py rl:=true` |
| VLA | `stack.launch.py vla:=true` |
| Exploration | `stack.launch.py explore:=true` |
| Gamepad | add `joy:=true` |

Goals go to the same topics as on the rover. Ctrl-C both terminals to stop,
and check `ps -eo args | grep "gz sim"` is empty before the next run.

---

## How the stack stacks

Each layer consumes the one below it. Nothing skips a level.

```
  ┌─────────────────────────────────────────────────────────┐
  │  5. NAVIGATION      navigation_pkg                      │
  │     goal in, /cmd_vel out. Publishes no TF.             │
  └───────────────────────────▲─────────────────────────────┘
                              │  /map  /scan  /odometry/filtered
  ┌───────────────────────────┴─────────────────────────────┐
  │  4. MAPPER          slam_toolbox | rtabmap | amcl       │
  │     owns map -> odom, exactly one at a time             │
  └───────────────────────────▲─────────────────────────────┘
                              │  /scan  /odometry/filtered
                              │  TF odom -> base_link
  ┌───────────────────────────┴─────────────────────────────┐
  │  2. PERCEPTION      sensor_fusion/bringup.launch.py     │
  │     robot model, ZED, Hokuyo, wheel odometry, EKF       │
  │     owns odom -> base_link                              │
  └───────────────────────────▲─────────────────────────────┘
                              │  roboclaw/wheel_encoders
  ┌───────────────────────────┴─────────────────────────────┐
  │  1. HARDWARE        roboclaw_driver.launch.py           │
  │     the ONLY process allowed to open the serial ports   │
  └───────────────────────────▲─────────────────────────────┘
                              │  /cmd_vel
  ┌───────────────────────────┴─────────────────────────────┐
  │  3. TELEOP          joy_teleop.launch.py                │
  │     start any time; publishes /cmd_vel and nothing else │
  └─────────────────────────────────────────────────────────┘
```

**Only terminal 1 has a hard ordering requirement.** It is the sole owner of
both RoboClaw serial ports, and RoboClaw's packet-serial protocol is half
duplex on a single UART. Two processes on one port interleave and corrupt each
other's packets. Sent to a motor controller, that is a safety problem, not a
dropped reading.

Terminal 3 can start whenever, since it only publishes `/cmd_vel`. Terminal 5
is the opposite: it needs all four layers below it.

---

## Before the first run

One-time setup, each owned by a package README:

| Step | Where |
|---|---|
| ZED SDK, matching your JetPack version | [`perception_pkg`](src/perception_pkg/README.md) |
| Laser on the `192.168.0.0/24` subnet | [`perception_pkg`](src/perception_pkg/README.md) |
| udev rule pinning the RoboClaw ports | [`low_level_control_pkg`](src/low_level_control_pkg/README.md) |
| Gamepad paired, axis mapping confirmed | [`low_level_control_pkg`](src/low_level_control_pkg/README.md) |
| `sudo apt install ros-jazzy-twist-mux` | started with the driver; without it nothing publishes `/cmd_vel` |
| VLA virtualenv and checkpoint (only for terminal 6) | [`vla_pkg`](src/vla_pkg/README.md) |
| `pip install --user --break-system-packages onnxruntime` and an exported policy (only for terminal 8) | [`rl_bridge`](src/rl_pkg/rl_bridge/README.md) |
| Cosmos3-Edge weights and the vLLM image (only for terminal 9) | [`cosmos_server`](src/cosmos_pkg/cosmos_server/README.md) |

Then build:

```bash
cd ~/helios_ws
colcon build --symlink-install
source install/setup.bash
```

`--symlink-install` matters: with it, edits to launch files, YAML and Python
nodes take effect on the next launch with no rebuild.

---

## Pre-flight

Sixty seconds of checks that save a confusing failure later.

```bash
ping -c2 192.168.0.10              # laser scanner replies
ls -l /dev/roboclaw_left /dev/roboclaw_right   # udev symlinks exist
ls /dev/input/js0                  # gamepad is paired and awake
```

| Check fails | What it means |
|---|---|
| No ping reply | Cable, or the Jetson's `end0` has no address on that subnet. `ip -brief link show end0` shows `NO-CARRIER` if unplugged. |
| Missing `/dev/roboclaw_*` | udev rule not installed, or the controllers are unpowered. `ls /dev/ttyACM*` shows whether they enumerated at all. |
| Missing `/dev/input/js0` | Gamepad asleep or unpaired. Press Home to wake it. |

> **Every terminal needs `source ~/helios_ws/install/setup.bash`.** This catches
> everyone at least once. The symptom is `Package 'sensor_fusion' not found`.

---

## Terminal 1: motors

```bash
ros2 launch low_level_control_pkg roboclaw_driver.launch.py
```

Starts four things: the sole owner of both serial ports, the two muxes, the
emergency stop, and the collision monitor. The driver subscribes to `/cmd_vel`
and publishes raw encoder counts on `roboclaw/wheel_encoders`.

Autonomy passes the collision monitor. The joystick and the e-stop join after
it, so the joystick outranks autonomy and the e-stop outranks both:

```
RL, VLA, Nav2 ──► autonomy_mux ──► collision_monitor ──► twist_mux ──► /cmd_vel ──► driver
                                     ▲ /scan, ZED, people    ▲ joystick, e-stop
```

| Input | Priority |
|---|---|
| `/cmd_vel_estop` zeros, from `estop_node` | 250 |
| `/cmd_vel_lock` latched lock, from `estop_node` | lock at 200 |
| `/cmd_vel_joy` teleop | 100 |
| `/cmd_vel_rl` the RL policy, terminal 8 | 30 |
| `/cmd_vel_walker` the VLA walker turning in place | 20 |
| `/cmd_vel_smoothed` Nav2 and the VLA | 10 |

The RL policy sits above Nav2 on purpose: it is the primary controller there,
and when `rl_bridge` stops publishing the 0.5 s timeout hands the rover back to
Nav2 by itself.

> **Press L on the gamepad to stop everything.** It latches: teleop and
> autonomy stay blocked until you hold **Start** for a second to clear it.
> `/estop/engaged` reports the state.
>
> This needs terminal 3 running, since the trigger is a gamepad button today.
> `/estop/request` works without it, and is where a GPIO button or an app will
> plug in later. Your battery cut switch remains the true last resort, at the
> cost of losing encoder counts and having to re-localise.

> **The joystick has no collision protection.** It bypasses the collision
> monitor so you can drive the rover out of a tight spot. Under teleop only you
> keep it off people and obstacles.
>
> **Autonomy does not move until terminal 2 is up.** The collision monitor
> slows any autonomous command that would bring the rover within 1.2 s of an
> obstacle or into a person's keep-out, and stops autonomy outright while the
> laser, the ZED cloud or person detection is silent. Moving away from an
> obstacle is never limited.

| Argument | Default | Effect |
|---|---|---|
| `collision_monitor` | `true` | `false` sends autonomy on unchecked. Wheels off the ground only |
| `people` | `true` | `false` drops the person keep-out source, as `sim_pkg` does |
| `source_timeout` | `1.0` | Seconds a sensor may be silent before the stop. `sim_pkg` passes 3.0; keep 1.0 on the rover |
| `driver` | `true` | `false` skips the serial driver, as `sim_pkg` does |

Everything else is in `low_level_control_pkg/config/roboclaw.yaml`,
`twist_mux.yaml`, `estop.yaml` and `collision_monitor.yaml`.

**Expect on startup:** a line reporting each controller's QPPS. A value near
**7590** is correct. A wildly different number means the controller's EEPROM
was reflashed, and every speed command will be scaled wrong.

```bash
ros2 topic hz roboclaw/wheel_encoders     # ~30 Hz
ros2 topic info /cmd_vel --verbose        # publisher should be twist_mux
ros2 topic echo /estop/engaged --once     # false
```

---

## Terminal 2: sensors and fused odometry

```bash
ros2 launch sensor_fusion bringup.launch.py
```

**Keep the rover still for the first ~5 seconds.** The ZED aligns its internal
sense of "down" against gravity at startup. Moving during that prints
`Gravity alignment issues detected` and starts the run with a worse estimate.

This one launch file starts seven things:

| What | Publishes |
|---|---|
| `robot_state_publisher` (helios_description) | `base_link` and every frame below it |
| `wheel_odometry_node` | `/wheel/odometry` |
| ZED 2i wrapper | RGB-D at 30 Hz, `/zed/zed_node/odom`, IMU |
| `zed_odom_covariance_node` | `/zed/odom_with_cov` |
| `person_obstacles` | `/people/*`: detected people as obstacles for the costmaps and the collision monitor |
| Hokuyo `urg_node2` | `/scan` |
| `ekf_filter_node` | `/odometry/filtered` + TF `odom -> base_link` |

| Argument | Default | Use |
|---|---|---|
| `camera` | `true` | `false` to bring the rover up without the ZED |
| `lidar` | `true` | `false` to bring it up without the Hokuyo |
| `rviz` | `false` | `true` opens the sensor-check layout |

First launch after installing the SDK takes several minutes while the ZED
optimises its AI depth models for this GPU, and about 5 more for the object
detection model. It only happens once, and the camera looks frozen while it
runs. **Autonomy cannot drive until person detection is publishing:** the
collision monitor treats a silent detector as a reason to stop.

```bash
ros2 topic hz /scan                  # ~40 Hz
ros2 topic hz /odometry/filtered     # ~30 Hz
ros2 topic hz /people/keep_out       # person detection alive, even with nobody in view
ros2 run tf2_ros tf2_echo odom base_link
```

---

## Terminal 3: joystick

```bash
ros2 launch low_level_control_pkg joy_teleop.launch.py
```

| Argument | Default |
|---|---|
| `joy_dev` | `/dev/input/js0` |

**Hold the right shoulder button (R) to drive.** Release it and the rover
stops. That is a deadman switch and it is deliberate.

| Control | Motion |
|---|---|
| Left stick Y | forward / back |
| Left stick X | strafe left / right |
| Right stick X | rotate |

Full deflection is 0.40 m/s and 0.8 rad/s, about 27% of what the wheels can
actually do. That margin is deliberate traction headroom.

```bash
ros2 topic echo /joy      # sticks should move the numbers
ros2 topic echo /cmd_vel  # only nonzero while R is held
```

---

## Terminal 4: pick exactly one mapper

All three publish `map -> odom`. Running two means two nodes fighting over one
transform, which shows up as the robot appearing in two places in RViz.

| Goal | Command |
|---|---|
| Build a 2D floor plan | `ros2 launch mapping_localization_pkg slam_toolbox.launch.py` |
| Build a 3D coloured map | `ros2 launch mapping_localization_pkg rtabmap.launch.py` |
| Reuse a saved 2D map | `ros2 launch mapping_localization_pkg amcl_localization.launch.py map:=<path>.yaml` (self-relocalizes; add `recovery:=false` to disable) |

**The one documented exception:** `rtabmap.launch.py` defaults to
`publish_tf_map:=false`, so it can run *alongside* slam_toolbox to evaluate 3D
mapping without taking over the transform. Set `publish_tf_map:=true` only when
slam_toolbox is stopped.

### slam_toolbox

```bash
ros2 launch mapping_localization_pkg slam_toolbox.launch.py rviz:=true
```

| Argument | Default | Notes |
|---|---|---|
| `rviz` | `false` | Opens `slam.rviz` |
| `localization` | `false` | `true` reuses a `.posegraph` instead of mapping |
| `map_file_name` | `''` | Prefix, no extension. Required when localizing. |
| `map_start_pose` | `[0.0, 0.0, 0.0]` | Required when localizing, unless `map_start_at_dock` |
| `map_start_at_dock` | `false` | |

### rtabmap

```bash
ros2 launch mapping_localization_pkg rtabmap.launch.py rviz:=true
```

| Argument | Default | Notes |
|---|---|---|
| `publish_tf_map` | `false` | `true` makes it the TF authority. Stop slam_toolbox first. |
| `localization` | `false` | `true` localizes against `database_path` |
| `run_name` | timestamp | Names the run's database |
| `database_path` | `maps/rtabmap_<run_name>.db` | Absolute path. Overrides `run_name`. |
| `rviz` | `false` | Opens `rtabmap.rviz` |
| `rtabmap_viz` | `false` | **Leave off during a real run.** See below. |

> **Do not run `rtabmap_viz:=true` while mapping.** It was measured pushing
> load average to 6.9-10.6 and RTAB-Map's own frame time from 0.176 s to
> 0.374 s. Inspect the saved database afterwards with
> `rtabmap-databaseViewer` instead.

In RViz, watch **MapGraph**: neighbour links draw blue, global loop closures
draw **red**. Red links appearing when you revisit somewhere is the fastest
read on whether a run is healthy. A bare blue chain means nothing is closing.

### AMCL, to reuse a saved map

```bash
ros2 launch mapping_localization_pkg amcl_localization.launch.py \
    map:=$HOME/helios_ws/src/mapping_localization_pkg/slam_toolbox/maps/slam_toolbox_20260728_175429.yaml \
    rviz:=true
```

`map` is required and has no default. Saved maps live in
`src/mapping_localization_pkg/slam_toolbox/maps/`.

**After launching, the rover does not know where it is.** Give it a pose:

- RViz **2D Pose Estimate**: click the position, drag the heading.
- Or `ros2 service call /reinitialize_global_localization std_srvs/srv/Empty`
  to scatter particles over the whole map.

Then **drive**. AMCL only updates after 0.20 m or 0.20 rad of motion, so a
stationary rover never converges. Watch `/particlecloud` tighten as it goes.

Heading is less forgiving than position: the default yaw spread is about
±0.5 rad. Half a metre off recovers; 90° off usually does not.

**You normally do not have to do any of the above.** `amcl_recovery` starts
with AMCL and re-localizes the rover by itself, at startup and whenever it goes
lost later. It spins, then drives short legs picked from Nav2's local costmap,
until the particle cloud tightens.

It also notices being **picked up and carried**: wheels still while the camera
reports motion is a signature nothing else produces, and it recovers once the
rover is set back down.

It needs **terminal 5 (Nav2) running**, since the local costmap and the
spin / drive_on_heading behaviors live there. Without Nav2 it stays passive and
the manual pose estimate above is still how you do it.

**The rover drives itself with no deadman.** To stop it, or to force it:

```bash
ros2 service call /amcl_recovery/abort std_srvs/srv/Trigger
ros2 service call /amcl_recovery/relocalize std_srvs/srv/Trigger
```

Turn it off with `recovery:=false` on the AMCL launch, or `enabled: false`
under `amcl_recovery` in `amcl.yaml`. Details in the
[`mapping_localization_pkg` README](src/mapping_localization_pkg/README.md).

---

## Terminal 5: autonomous navigation

Only if you want the rover to drive itself. Skip for pure mapping runs.

```bash
ros2 launch navigation_pkg navigation.launch.py rviz:=true
```

Starts five Nav2 servers plus a lifecycle manager. Set a goal with the **Nav2
Goal** tool in RViz.

| Argument | Default | Effect |
|---|---|---|
| `params_file` | the package's `nav2_params.yaml` | Alternative parameter set |
| `autostart` | `true` | `false` leaves servers unconfigured |
| `rviz` | `false` | Navigation layout. Costs CPU. |

> **Leave terminal 3 running.** `twist_mux` ranks the joystick above Nav2, so
> holding the deadman takes over mid-goal and releasing it hands control back.
> That is your fastest manual override.
>
> **There is still no deadman in autonomous mode.** Nothing has to be held for
> Nav2 to drive. Ctrl+C on this terminal stops new commands; the driver's
> `cmd_timeout` (0.5 s) then ramps to a stop.

Also know that **the laser plane sits 0.176 m above the ground**, so anything
shorter than that is invisible to the costmaps. Nav2 will drive into it.

```bash
ros2 lifecycle get /controller_server    # expect: active [3]
ros2 topic hz /local_costmap/costmap     # ~2 Hz
ros2 topic hz /cmd_vel                   # only while a goal is active
```

---

## Terminal 6: VLA navigation (optional)

Drive to a goal given as a **sentence**, a **photo**, or a **2D pose**, using a
learned policy instead of the global planner.

**Needs terminal 5 already running.** This bypasses Nav2's planner but still
hands its paths to `controller_server`, so MPPI and the costmaps are what keep
the rover off obstacles. Without them the policy drives blind.

One-time setup (virtualenv, 415 MB checkpoint, submodule) is in
[`src/vla_pkg/README.md`](src/vla_pkg/README.md).

```bash
ros2 launch vla_bridge vla_navigation.launch.py
```

Starts three processes: the policy server (outside ROS, in its own
virtualenv), `vla_bridge_node`, and `path_arbiter_node`. Add `walker:=true` for
a fourth, `subgoal_walker_node`, which is what you want for anything further
than about a metre.

Then give it a goal, exactly one kind at a time:

```bash
# language
ros2 topic pub --once /vla/goal_text std_msgs/msg/String "{data: 'the blue chair'}"

# clear it
ros2 topic pub --once /vla/goal_text std_msgs/msg/String "{data: ''}"
```

For a pose goal, point RViz's **2D Goal Pose** tool at `/vla/goal_pose`, or at
`/vla/route_goal` with `walker:=true`.

| Argument | Default | Effect |
|---|---|---|
| `start_server` | `true` | `false` to use an already-running policy server |
| `endpoint` | `http://127.0.0.1:8777/act` | A workstation IP also works |
| `walker` | `false` | `true` routes goals through the planner; they then go to `/vla/route_goal` |
| `params_file` | the package's `vla_bridge.yaml` | Alternative parameter set |
| `workspace` | `~/helios_ws` | Where `.venvs/` and `src/vla_pkg/` live |

**Use `walker:=true` for any goal past about a metre.** The policy predicts
roughly 1 m per chunk and holds no map, so a distant goal makes it drive at the
bearing until an obstacle stops it. With the walker, `planner_server` chooses
the route and the policy only ever sees the short-goal case it handles well.
The walker also turns the rover before handing over, which nothing else can do:
the policy only proposes forward motion, and `RotationShimController` aligns to
the chunk, which always reads as straight ahead.

> **Do not use the Nav2 Goal tool while this is running.** Both would command
> the same controller. That is why the pose goal here is `/vla/goal_pose` and
> not `/goal_pose`, which `bt_navigator` owns.
>
> **Leave terminal 3 running**, same as for terminal 5. The joystick outranks
> the policy, so holding the deadman is how you take a VLA run away from it.

**Run the ZED with depth off in this mode.** The policy needs RGB only, and
NEURAL_LIGHT depth is the documented cause of the EKF starvation described in
the rtabmap README. Pair this with AMCL rather than RTAB-Map.

The policy is **un-adapted to this rover**: it has never seen this camera
height or field of view, it will not strafe, and it knows nothing about the
0.40 m/s cap. Treat its first outings as experiments.

```bash
curl -s localhost:8777/health            # {"ready":true,...}
ros2 topic hz   /vla/plan                # ~5 Hz once a goal is set
ros2 topic echo /vla/status --once       # ok modality=7 policy=95ms warm=True
ros2 topic echo /vla/arbiter_status --once
```

First time out, put a Path display on `/vla/plan` in RViz **with the motors
unplugged** and check the trajectory points where the camera is looking.

---

## Terminal 7: autonomous exploration (optional)

Map an **unknown** space with no goals from you at all. Frontier detection
finds the boundaries between mapped and unmapped space; a goal selector picks
one at a time and drives to it.

**Needs terminal 6 with `walker:=true`, and terminal 4 must be `slam_toolbox`
in mapping mode.** Not AMCL: exploration needs a map that grows. With a fixed
map there is no unknown space to find, and the selector will say so.

```bash
ros2 launch mapping_localization_pkg exploration.launch.py
```

| Argument | Default | Effect |
|---|---|---|
| `goal_topic` | `/vla/route_goal` | `/goal_pose` drives with Nav2 instead of the policy |
| `start_enabled` | `true` | `false` waits for `/exploration/enable` |
| `params_file` | the package's `exploration.yaml` | Alternative parameter set |

Pause and resume mid-run without restarting anything:

```bash
ros2 topic pub -t 4 -r 2 /exploration/enable std_msgs/msg/Bool "{data: false}"
ros2 topic pub -t 4 -r 2 /exploration/enable std_msgs/msg/Bool "{data: true}"
```

Watch it decide:

```bash
ros2 topic echo /exploration/frontier_status   # "9 frontiers, largest 21.40 m"
ros2 topic echo /exploration/selector_status   # "driving to (7.63, 8.87), 6.03 m"
ros2 topic echo /vla/walker_status             # "turning to face the carrot"
```

In RViz add a **MarkerArray** on `/exploration/frontier_markers`. Each arrow is
a frontier pointing the way it faces; longer and greener means wider.

> **Launch order matters here.** The selector publishes a goal only when its
> choice changes, so starting it before the walker means the first goal is
> missed. It self-heals after one `attempt_window` (25 s), at the cost of a
> spurious rejection, but starting terminal 6 first avoids it.

**Stop it the same way you stop anything else:** the joystick deadman outranks
every autonomous input, and the e-stop outranks that.

The detail of how frontiers are found and ranked is in
[`src/mapping_localization_pkg/README.md`](src/mapping_localization_pkg/README.md#exploring-an-unknown-space).

---

## Terminal 8: RL policy navigation (optional)

Drive to a 2D pose with the policy trained in MuJoCo, instead of Nav2's
controller.

**Needs terminal 5 running, for `planner_server` alone.** Unlike terminal 6,
this does not hand paths to `controller_server`: the policy steers the rover
itself on `/cmd_vel_rl` at priority 30, above Nav2. Nav2 is the fallback
underneath, which the 0.5 s `twist_mux` timeout selects on its own if this node
stops. Pair it with AMCL (terminal 4), since the policy needs the `map` frame
and `planner_server` needs a map to plan on.

One-time setup, since `onnxruntime` has no apt package on 24.04:

```bash
pip install --user --break-system-packages onnxruntime
colcon build --packages-select rl_bridge --symlink-install
```

```bash
ros2 launch rl_bridge rl_bridge.launch.py \
    policy:=$HOME/helios_ws/src/rl_pkg/rl_sim/policies/tracker_v3.onnx \
    speed_scale:=0.6
```

Deploy `tracker_v3.onnx`. `tracker_v1` and `tracker_v2` were trained in an
older velocity envelope and action mapping and must not be deployed: under
the current ones their strafe is 7.5x larger, their inputs rescale and their
forward speeds shift.

Then give it a goal. Point RViz's **2D Goal Pose** tool at `/rl/goal_pose`, or:

```bash
ros2 topic pub --once /rl/goal_pose geometry_msgs/PoseStamped \
    '{header: {frame_id: map}, pose: {position: {x: 2.0, y: 1.0}, orientation: {w: 1.0}}}'

# stand down: a non-finite position clears the goal
ros2 topic pub --once /rl/goal_pose geometry_msgs/PoseStamped \
    '{header: {frame_id: map}, pose: {position: {x: .nan, y: .nan}}}'
```

| Argument | Default | Effect |
|---|---|---|
| `policy` | required | The exported `.onnx` |
| `speed_scale` | `1.0` | Leash on the published twist; `1.0` is 0.40 m/s |
| `blind_yaw_feedback` | `true` | Zeroes the two wz channels, which cuts the policy's yaw oscillation by about a third |
| `config` | the package's `rl_bridge.yaml` | Alternative parameter set |

> **Do not use the Nav2 Goal tool while this is running.** Both would drive.
> That is why the goal here is `/rl/goal_pose` and not `/goal_pose`.
>
> **Leave terminal 3 running.** The joystick outranks the policy, so holding
> the deadman is how you take an RL run away from it.

**The RL policy does not avoid obstacles.** It follows the planner's route;
for tracker_v1, replacing its entire scan with noise cost nothing measurable, and
tracker_v3 has not been tested for it. It is also
running laser-only, while it trained on a scan fused with ZED depth, so it is
blind below the 0.176 m laser plane. Treat the first outings as experiments,
start at `speed_scale:=0.6`, and keep a hand on the deadman.

```bash
ros2 topic echo /rl/status --once   # driving | clearance 1.42 m | carrot +3 deg
ros2 topic hz   /cmd_vel_rl         # ~20.8 Hz while a goal is active
```

What it measures, what it cannot do, and the parameters in full are in
[`src/rl_pkg/rl_bridge/README.md`](src/rl_pkg/rl_bridge/README.md).

### Supervised: RL first, Nav2 when it fails

Add the supervisor and send goals to `/mission/goal_pose` instead. It gives
each goal to the policy, and hands the same goal to Nav2 when the policy goes
silent, reports a fault for 2 s, or gains under 0.3 m in 15 s. When Nav2 fails
or stalls too, it waits 10 s and asks Nav2 again, for as long as the goal
stands.

```bash
ros2 launch rl_supervisor rl_supervisor.launch.py
ros2 topic pub --once /mission/goal_pose geometry_msgs/PoseStamped \
    '{header: {frame_id: map}, pose: {position: {x: 2.0, y: 1.0}, orientation: {w: 1.0}}}'
ros2 topic echo /supervisor/status   # {"mode": "rl", "reason": "rl driving", ...}
```

> **Use one goal topic at a time.** With the supervisor running, a goal sent
> straight to `/rl/goal_pose` or Nav2 bypasses it.

Details in [`src/rl_pkg/rl_supervisor/README.md`](src/rl_pkg/rl_supervisor/README.md).

## Terminal 9: Cosmos goal reasoning (optional)

Name a target in words, by voice or with a photo; Cosmos3-Edge finds it in
the camera image and the bridge publishes a map goal 0.6 m short of it.

Goals go to `/mission/goal_pose`, so **the rover drives to them only while the
supervisor from terminal 8 runs**. Without it this is a dry run. It needs
terminal 2 (ZED RGB and depth) and terminal 4 (`map` frame).

One-time setup:

```bash
hf auth login
~/helios_ws/src/cosmos_pkg/cosmos_server/download_model.sh   # 7.3 GB
docker pull vllm/vllm-openai:cosmos3                          # 20 GB, on the SSD
colcon build --packages-up-to cosmos_bridge --symlink-install
```

Start the reasoner (about 2.5 min to load), then the bridge:

```bash
cd ~/helios_ws/src/cosmos_pkg/cosmos_server && docker compose up -d
docker compose logs -f        # wait for "Application startup complete"

ros2 launch cosmos_bridge cosmos_bridge.launch.py
ros2 run cosmos_bridge send_goal the door      # waits for the bridge to confirm
ros2 topic echo /cosmos/decision
```

Two commands need no object and no reasoner:

```bash
ros2 run cosmos_bridge send_goal explore       # drive to every opening, then stay put (needs the frontier detector below)
ros2 run cosmos_bridge send_goal go home       # back to where the rover got its first goal
```

Otherwise name an **object** ("the fridge"), not a room or a direction: the
reasoner can only point at something in the picture. The bridge's own terminal also prints
every decision.

**To search an unknown room**, run `slam_toolbox` in mapping mode as terminal
4 and add the frontier detector without its own goal selector. While the target
is out of view the bridge drives to frontiers, and it switches to the target
the moment it sees it:

```bash
ros2 launch mapping_localization_pkg exploration.launch.py selector:=false
```

**To send a photo instead of words**, publish the file. The reasoner names
what it shows ("the blue recycling bin") and that phrase becomes the target:

```bash
ros2 run cosmos_bridge send_goal_image ~/photos/bin.jpg
```

**To speak instead of typing**, start the speech-to-text server and the
push-to-talk node. It needs a USB microphone (the Orin has no built-in one)
and terminal 1's gamepad. Hold **A** (button 0), speak, release:

```bash
# once
python3 -m venv ~/helios_ws/.venvs/voice
~/helios_ws/.venvs/voice/bin/pip install -r ~/helios_ws/src/cosmos_pkg/voice_server/requirements.txt
~/helios_ws/src/cosmos_pkg/voice_server/download_model.sh     # 141 MB
colcon build --packages-up-to voice_bridge --symlink-install

# each run
(unset PYTHONPATH; ~/helios_ws/.venvs/voice/bin/python ~/helios_ws/src/cosmos_pkg/voice_server/stt_server.py) &
ros2 launch voice_bridge voice_bridge.launch.py
```

| Say | Result |
|---|---|
| "go to the red crate", "rover, find the blue bin" | target set |
| "explore", "go home" | the two commands above |
| "stop", "cancel" | target cleared, mission cancelled |
| anything else | logged on `/voice/transcript`, ignored |

Voice "stop" ends the mission; it is **not** an emergency stop. The e-stop
stays on the gamepad's L shoulder.

The mission ends when the rover arrives. Cancel it earlier with
`ros2 run cosmos_bridge send_goal stop`. If that prints `NOT CONFIRMED`, use the
e-stop. Stop the server with `docker compose down` to free its ~7.5 GB.

| Check | Expected |
|---|---|
| `/cosmos/decision` | one JSON report every 2 s while a target is set |
| `note` | `goal published`, `target not in view`, `could not reach the ...`, `arrived, mission complete`, or the reason no goal came out |
| `/mission/goal_pose` in RViz | a pose 0.6 m short of the target, facing it |

Details in [`src/cosmos_pkg/README.md`](src/cosmos_pkg/README.md).

---

## Saving a run

### slam_toolbox

Both formats, all four files, one shared name:

```bash
S=~/helios_ws/src/mapping_localization_pkg/slam_toolbox/scripts
$S/save_slam.sh lab_corridor
```

| Output | Read by |
|---|---|
| `.pgm` + `.yaml` | AMCL, nav2 costmaps, any image viewer |
| `.posegraph` + `.data` | slam_toolbox, the only format you can keep mapping from |

Neither substitutes for the other, which is why the script writes both.
`--map-only` / `--graph-only` narrow it if you want just one.

### rtabmap

**The run is already saved.** Ctrl+C writes the whole session into the `.db`.
Use **Ctrl+C, never `kill -9`**: a SIGKILL skips the save and the run is gone.

The script only extracts formats other tools can open, and the two halves have
opposite timing requirements:

```bash
S=~/helios_ws/src/mapping_localization_pkg/rtabmap/scripts
$S/save_rtabmap.sh lab_run --map-only      # BEFORE Ctrl+C: .pgm + .yaml
$S/save_rtabmap.sh lab_run --cloud-only    # AFTER  Ctrl+C: _cloud.ply
```

The `.pgm` half is a live capture of `/rtabmap/map` and there is no offline
exporter for it. Miss it and you have to redrive the run.

---

## Verifying the whole stack

Run these with everything up.

```bash
ros2 topic hz /scan                  # laser        ~40 Hz
ros2 topic hz /odometry/filtered     # fused pose   ~30 Hz
ros2 topic hz /map                   # once a mapper is running
ros2 run tf2_tools view_frames       # writes frames.pdf
```

The transform tree must be **one connected tree** with a single owner per edge:

| Edge | Owner |
|---|---|
| `map -> odom` | the mapper in terminal 4 |
| `odom -> base_link` | `ekf_filter_node` |
| `base_link -> everything` | `robot_state_publisher` |

A frame with two parents, or one appearing twice, is the whole problem. List
publishers with `ros2 topic info /tf --verbose`.

**The end-to-end check:** push the rover forward about a metre by hand and
watch `ros2 topic echo /odometry/filtered`. `pose.position.x` should increase
by roughly that much.

**The map quality check:** drive a loop back to where you started. The corridor
you began in should land on itself, not beside itself.

---

## Shutting down

Reverse order, and Ctrl+C each terminal rather than closing the window.

1. **The highest-numbered terminal first**, so no further `/cmd_vel` is issued
   while the rest comes down: exploration (7), then the VLA policy (6), then
   navigation (5).
2. **Terminal 4**, especially rtabmap, which writes its database on Ctrl+C.
3. Terminal 3, the joystick.
4. Terminal 2, the sensors.
5. Terminal 1 last. It stops the motors and closes the serial ports on the way
   out.

Check nothing is left holding a port before relaunching:

```bash
pgrep -a -f "ros2 launch|roboclaw_driver_node|zed" || echo "clean"
```

---

## When something does not come up

| Symptom | Cause | Fix |
|---|---|---|
| `Package 'x' not found` | Terminal not sourced | `source ~/helios_ws/install/setup.bash` |
| `could not open ethernet port` | Laser's TCP port not ready yet | Wait a few seconds and relaunch. Confirm with `ping 192.168.0.10` |
| `Gravity alignment issues detected` | Rover moved during ZED startup | Keep it still ~5 s while terminal 2 starts, then relaunch |
| Rover will not move | Deadman not held, or gamepad asleep | Hold R. Check `ros2 topic echo /joy` responds |
| Rover will not move, and R does nothing | The e-stop is latched | `ros2 topic echo /estop/engaged`. Hold **Start** for a second to clear |
| Joystick drives but autonomy does not, `/cmd_vel_mux` carries the command | Collision monitor: a sensor or person detection is silent, an obstacle is within 1.2 s of travel, or a person is within the keep-out | Start terminal 2. The monitor's log says `invalid source` when a source is missing; check `ros2 topic hz /people/keep_out`; `ros2 topic echo /collision_monitor_state` shows which zone acted |
| Rover rotates back and forth without arriving | `controller_server` aborting on the progress checker, so the behavior tree runs `Spin` and `BackUp` against the controller | Check the log for `Failed to make progress`. `progress_checker` must be `PoseProgressChecker`, which counts rotation as progress |
| Wheels move wrong direction | Sign or axis mapping | `invert_*` in `roboclaw.yaml` fixes wheels; `invert_vx` etc. in `teleop.yaml` fixes sticks |
| Two robot positions in RViz | Two nodes publishing one transform | Only one terminal-4 mapper at a time |
| Laser node appears as `/zed_node` | Launch-argument leak between includes | Already handled in `bringup.launch.py`; if it recurs, check `node_name` is still passed explicitly |
| RTAB-Map drops frames, patchy map | Jetson overloaded | Turn off `rtabmap_viz`. Consider running RViz on a laptop instead |
| `/map` never publishes | slam_toolbox processed zero scans | It gates on translation, not rotation. Drive forward, do not only spin |
| Map is skewed after a loop | Odometry yaw drift | See `wheel_odometry.yaml`'s `yaw_scale` note |
| `planner_server` stuck inactive | It blocks on `map -> odom`. Everything else still activates by design | Expected until AMCL localizes. Planning needs it; driving does not |
| Rover never self-relocalizes | Nav2 not running, or AMCL not active | `amcl_recovery` needs `/local_costmap/costmap` plus the `spin` and `drive_on_heading` servers, and polls `/amcl/get_state` before acting |
| Rover drives off on its own after launch | `amcl_recovery` doing its job | Expected. `ros2 service call /amcl_recovery/abort std_srvs/srv/Trigger`, or launch with `recovery:=false` |
| Map smears / walls double while turning | `transform_time_offset` too large | It is lag, not extrapolation. Keep it at 0.02 in `ekf.yaml` |
| `rviz2` over SSH: `qt.qpa.xcb: could not connect to display` | No X display on the SSH session | `ssh -X` (or `-Y`) from the laptop, or run RViz on the Jetson's own monitor. RViz on the Jetson also costs CPU the ZED needs |
| RTAB-Map cloud full of stray points in mid-air | Export filtering is off | Stereo flying pixels. Enable the radius outlier filter in `~/.ros/rtabmapGUI.ini` before exporting |

---

## Quick reference

```bash
# every terminal
source ~/helios_ws/install/setup.bash

# 1  motors            (first, owns the serial ports)
ros2 launch low_level_control_pkg roboclaw_driver.launch.py

# 2  sensors + EKF     (hold still 5 s)
ros2 launch sensor_fusion bringup.launch.py

# 3  joystick          (hold R to drive)
ros2 launch low_level_control_pkg joy_teleop.launch.py

# 4  ONE of:
ros2 launch mapping_localization_pkg slam_toolbox.launch.py rviz:=true
ros2 launch mapping_localization_pkg rtabmap.launch.py rviz:=true
ros2 launch mapping_localization_pkg amcl_localization.launch.py map:=<path>.yaml

# 5  autonomy (leave 3 running, the joystick outranks it)
ros2 launch navigation_pkg navigation.launch.py rviz:=true

# 6  VLA policy (needs 5 running; walker:=true for goals past ~1 m)
ros2 launch vla_bridge vla_navigation.launch.py walker:=true
ros2 topic pub --once /vla/goal_text std_msgs/msg/String "{data: 'the blue chair'}"

# 7  explore an unknown space (needs 6 with walker:=true, and 4 = slam_toolbox)
ros2 launch mapping_localization_pkg exploration.launch.py
ros2 topic pub -t 4 -r 2 /exploration/enable std_msgs/msg/Bool "{data: false}"

# 8  RL policy (needs 5 for planner_server, and 4 = AMCL; does not avoid obstacles)
ros2 launch rl_bridge rl_bridge.launch.py \
    policy:=$HOME/helios_ws/src/rl_pkg/rl_sim/policies/tracker_v3.onnx speed_scale:=0.6
ros2 launch rl_supervisor rl_supervisor.launch.py   # optional: goals on /mission/goal_pose, Nav2 fallback

# 9  Cosmos goal reasoning (needs 2 and 4; drives only with the supervisor from 8)
(cd ~/helios_ws/src/cosmos_pkg/cosmos_server && docker compose up -d)
ros2 launch cosmos_bridge cosmos_bridge.launch.py
ros2 launch mapping_localization_pkg exploration.launch.py selector:=false   # optional: search unknown rooms
ros2 run cosmos_bridge send_goal the door                                     # send_goal stop cancels
ros2 run cosmos_bridge send_goal_image photo.jpg                             # or a photo goal
ros2 launch voice_bridge voice_bridge.launch.py                              # or voice: hold A, speak (needs voice_server)

# save
~/helios_ws/src/mapping_localization_pkg/slam_toolbox/scripts/save_slam.sh <name>
~/helios_ws/src/mapping_localization_pkg/rtabmap/scripts/save_rtabmap.sh <name> --map-only
```

---

## Where to read next

- [Root README](README.md): what the system is and how the pieces fit
- [`helios_description`](src/helios_description/README.md): the robot model and mount offsets
- [`low_level_control_pkg`](src/low_level_control_pkg/README.md): motors, teleop, calibration
- [`perception_pkg`](src/perception_pkg/README.md): sensors and sensor fusion
- [`mapping_localization_pkg`](src/mapping_localization_pkg/README.md): the three mappers in depth
- [`navigation_pkg`](src/navigation_pkg/README.md): Nav2, and the mecanum-specific tuning
- [`vla_pkg`](src/vla_pkg/README.md): the OmniVLA policy, and how it feeds Nav2
- [`rl_pkg`](src/rl_pkg/README.md): the RL policy, how it is trained, and what
  it measures on the robot
- [`cosmos_pkg`](src/cosmos_pkg/README.md): Cosmos3-Edge goal reasoning, and what
  it is and is not trusted with
- [`sim_pkg`](src/sim_pkg/README.md): the Gazebo simulation, what it models
  and what it does not
