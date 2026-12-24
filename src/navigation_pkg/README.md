# navigation_pkg

Autonomous navigation: give Helios a goal pose, and it plans a route and drives
there while avoiding what it sees.

This package contains **no algorithms**. Every node it launches is an upstream
Nav2 server. What lives here is the configuration and launch wiring that makes
Nav2 work with *this* robot: a mecanum base that can strafe, an EKF that already
owns `odom -> base_link`, and a Jetson that is already busy.

Read [the root README](../../README.md) for the system overview and
[launch_helios.md](../../launch_helios.md) for how to run the whole stack.

---

## Where it sits

```
   goal sources
     RViz "2D Goal Pose"  ──► /goal_pose ──────────────┐
     RViz "Nav2 Goal", rl_supervisor ──► navigate_to_pose action
                                                       │
   ┌───────────────────────────────────────────────────▼────┐
   │  navigation_pkg                                        │
   │    bt_navigator ──► planner_server (SmacPlanner2D)     │
   │          │               │ /plan                       │
   │          ▼               ▼                             │
   │    controller_server: FollowPath (RotationShim + MPPI) │
   │    behavior_server:   spin, backup, drive_on_heading,  │
   │                       wait                             │
   │          │ /cmd_vel_nav                                │
   │          ▼                                             │
   │    velocity_smoother                                   │
   └──────────┬─────────────────────────────────────────────┘
              │ /cmd_vel_smoothed
              ▼
   low_level_control_pkg: autonomy_mux ─► collision_monitor ─► twist_mux ─► driver

   inputs:  /map, map -> odom          mapping_localization_pkg
            /odometry/filtered,        perception_pkg (sensor_fusion)
            odom -> base_link
            /scan, ZED point cloud     sensors
            /people/personal_space,    person_obstacles
            /people/clearing
```

**Nav2 publishes no transforms.** The EKF owns `odom -> base_link`; whichever
mapper runs owns `map -> odom`.

| Upstream (feeds Nav2) | Downstream (Nav2 feeds) |
|---|---|
| [`mapping_localization_pkg`](../mapping_localization_pkg/README.md): `/map`, `map -> odom` | `autonomy_mux` in [`low_level_control_pkg`](../low_level_control_pkg/README.md), priority 10 under the RL policy's 30 |
| [`sensor_fusion`](../perception_pkg/sensor_fusion/README.md): `/odometry/filtered`, `odom -> base_link` | [`rl_supervisor`](../rl_pkg/rl_supervisor/README.md) uses `navigate_to_pose` as the fallback controller |
| [`person_obstacles`](../perception_pkg/camera/person_obstacles/README.md): people disks for the costmaps | |
| [`helios_description`](../helios_description/README.md): footprint and sensor heights | |

---

## Files

| Path | What it holds |
|---|---|
| `config/nav2_params.yaml` | Every server's parameters, in one file |
| `launch/navigation.launch.py` | Starts 5 servers plus the lifecycle manager, and optionally RViz |
| `rviz/navigation.rviz` | Map, costmaps, plans, footprint, camera, and the goal tools |
| `CMakeLists.txt` | Installs `config/`, `launch/`, `rviz/` into `share/` |

---

## What gets launched

| Node | Job |
|---|---|
| `controller_server` | `FollowPath`: RotationShim wrapping MPPI; owns the local costmap |
| `planner_server` | `SmacPlanner2D` global planning; owns the global costmap |
| `behavior_server` | Recovery behaviors: spin, backup, drive_on_heading, wait |
| `bt_navigator` | Runs Nav2's default `navigate_to_pose_w_replanning_and_recovery` tree |
| `velocity_smoother` | Ramps `/cmd_vel_nav` into `/cmd_vel_smoothed` |
| `lifecycle_manager_navigation` | Configures and activates the five, in order |

Not launched: `smoother_server`, `waypoint_follower`, `docking_server`. Nothing
uses them and the Jetson is CPU-bound by the ZED. Nav2's `collision_monitor`
does run, but it is started with the driver in `low_level_control_pkg`.
`nav2_bringup` is not a dependency: the launch file wires the lifecycle itself.

**Activation order matters.** The manager stops at the first node that will
not activate and never retries.

```
controller_server   ┐
behavior_server     │ need only odom -> base_link, from the EKF
velocity_smoother   │
bt_navigator        ┘
planner_server      <- carries the GLOBAL costmap: blocks on map -> odom
```

`planner_server` is last so a rover that is not yet localized still has its
behaviors, which `amcl_recovery` drives to localize itself. `behavior_server`
activates without `map -> odom` because `Spin` and `DriveOnHeading` work in
`local_frame: odom`.

---

## Driving style: nose-first, not crabbing

Helios *can* strafe, but the controller drives nose-first: face where you are
going, and use strafe as a correction axis only.

| Situation | What runs |
|---|---|
| Heading error to the path > `angular_dist_threshold` (0.50 rad) | The shim rotates in place, MPPI idle |
| Heading error below it | MPPI follows the path |
| Arrived at the goal position | The shim pivots to the goal heading (`rotate_to_goal_heading`) |

```
   new path ──► heading error vs path at forward_sampling_distance (0.50 m)
                      │
          ┌───────────┴───────────┐
   > angular_dist_threshold   < angular_dist_threshold
          ▼                       ▼
   rotate in place           MPPI follows the path
   (MPPI idle)               (nose-first, strafe trimmed)
```

**Why a shim.** MPPI publishes a weighted *average* of sampled trajectories. An
average of "turn" and "drive" is an arc, so MPPI alone cannot rotate in place
and then go straight. Forcing it with heading critics makes holding still the
cheapest option.

**Why `PoseProgressChecker`.** `SimpleProgressChecker` counts only translation,
so an in-place pivot reads as a stall. The controller would abort and the
recovery behaviors (`Spin`, `BackUp`) would fight the alignment.

**One controller and one goal checker, deliberately.** `bt_navigator` sends an
empty `goal_checker_id`, and Nav2 only falls back when there is a single
plugin. A second entry makes every goal abort.

### Critic balance

The MPPI critics pull against each other and must be changed as a set:

| Group | Critics | Role |
|---|---|---|
| Heading | `PreferForwardCritic` 16, `PathAngleCritic` 8, `GoalAngleCritic` 3 | Keep the nose pointed along the path |
| Progress | `PathAlignCritic` 10, `PathFollowCritic` 12 | Make forward motion worth something |

Heading far above progress and the optimizer holds still. Far below and the
rover crabs.

`motion_model` stays `"Omni"`: `DiffDrive` would forbid `vy` outright. For full
omnidirectional driving, raise `vy_max` / `vy_std` and lower
`PreferForwardCritic`.

`SmacPlanner2D` paths are 8-connected, with orientations in 45 degree steps.
`PathAlignCritic.use_path_orientations` is therefore off, and
`PathAngleCritic` handles heading instead.

---

## Key parameters

Geometry comes from `helios_description/urdf/base.xacro`. Re-measure there
first, then mirror it here.

| Parameter | Value | Why |
|---|---|---|
| `footprint` (local) | 0.38 x 0.38 m square | Wheels reach x = ±0.186, y = ±0.1875 |
| `footprint` (global) | 0.50 x 0.50 m square | Equal to the collision monitor's `FootprintApproach` box; a tighter route is one the monitor refuses to drive. Gaps under 0.5 m count as closed |
| `inflation_radius` / `cost_scaling_factor` (local) | 0.45 m, 12.0 /m | Cost decays to near zero by the radius, so there is no cost cliff for MPPI |
| `inflation_radius` / `cost_scaling_factor` (global) | 0.70 m, 6.0 /m | Wide and gentle: routes keep clear where there is room |
| `vx_max` / `wz_max` | 0.35 m/s, 0.80 rad/s | Below `roboclaw.yaml`'s 0.40 m/s; Nav2 is the cautious fallback under `rl_bridge` |
| `vy_max` / `vx_min` | 0.15 m/s, 0.0 m/s | Strafe is a correction axis; no reverse while following a path, `BackUp` handles dead ends |
| Smoother `min_velocity` vx | -0.20 m/s | Room for `BackUp` at 0.15 m/s |
| Smoother `max_accel` | 0.80 m/s² | `drive_accel` 5000 counts/s² is ~0.98 m/s² |
| Smoother `max_decel` | -0.65 m/s² | At least MPPI's `ax_min` (-0.60), so the smoother never brakes later than planned |
| `resolution` | 0.05 m/cell | Matches `slam_toolbox.yaml` |
| `always_send_full_costmap` (local) | `true` | Late subscribers such as `amcl_recovery` otherwise receive nothing |
| `allow_unknown` (planner) | `true` | Plans through unmapped space while SLAM fills it in |

### CPU, and what to turn up first

`batch_size` and `time_steps` are 1000 / 40, below the Nav2 defaults of
2000 / 56, because of the ZED's load. Cost scales with their product.

| If | Then |
|---|---|
| The controller misses 20 Hz | Lower `batch_size` first, then `time_steps` |
| There is CPU headroom | Raise `batch_size` toward 2000 |
| Paths clip corners | Raise `time_steps` for a longer horizon |

`CostCritic.consider_footprint: true` is exact but slower than the
inscribed-circle check that `false` selects.

---

## Obstacle sources

| Costmap layer | Source | Arc | Height band (above ground) | Range |
|---|---|---|---|---|
| `obstacle_layer` (voxel, both) | `/scan` | 270 deg | single plane at 0.196 m | 8 m global, 6 m local |
| `obstacle_layer` (voxel, both) | ZED `cloud_registered` | ~110 deg forward | 0.036 m to 0.58 m | 0.25 to 2.5 m |
| `people_layer` (both) | `/people/personal_space` marks, `/people/clearing` clears | ZED forward | 0.12 m disks | 8 m |

Both layers are 3D voxel grids (4 cm voxels, up to 0.56 m). In 2D, laser and
camera rays passing over a low object erased it as the rover closed in; in 3D
a ray clears only the voxels it crosses. The collision monitor reads this
memory through `costmap_obstacles` ([`low_level_control_pkg`](../low_level_control_pkg)).

Heights are z in `odom`. The EKF runs `two_d_mode`, so odom z = 0 is the
`base_link` plane at wheel-axle height, and the floor is at z = -0.076.

- **`min_obstacle_height: -0.040`** (ZED source) is the value to tune first.
  It sits 36 mm above the floor. Raise it toward 0 if stereo noise paints the
  floor; lower it toward -0.076 to catch flatter objects.
- **`zed_clearing`** reads the same cloud without the height band and only
  clears. Nav2 height-filters a cloud before clearing too, so without the floor
  and upper points, stale marks over open floor would stay forever.
- **2.5 m ZED range**: stereo depth error grows with the square of distance,
  and further out noise would mark phantom obstacles.
- **`people_layer`** is a separate layer so the 6 m clearing ring can wipe it
  every cycle (forgetting people who left) without erasing real obstacles.
  Each person is a lethal 0.45 m disk; if the gap is too narrow there is no
  route and the rover waits. Per-source heights must be set: their default of
  0.0 drops every point.
- The costmap is a permanent subscriber of the ZED cloud, so the SDK always
  computes it. `zed_custom_tuning` sets `point_cloud_res: REDUCED` to keep the
  GPU cost down.

---

## Build

```bash
sudo apt install ros-jazzy-nav2-controller ros-jazzy-nav2-mppi-controller \
                 ros-jazzy-nav2-rotation-shim-controller ros-jazzy-nav2-planner \
                 ros-jazzy-nav2-smac-planner ros-jazzy-nav2-bt-navigator \
                 ros-jazzy-nav2-behaviors ros-jazzy-nav2-velocity-smoother \
                 ros-jazzy-nav2-lifecycle-manager ros-jazzy-nav2-rviz-plugins
cd ~/helios_ws
colcon build --packages-select navigation_pkg --symlink-install
source install/setup.bash
```

The package installs config and launch files only; the servers come from apt.

## Run

Nav2 sits on top of a running stack (terminals 1, 2 and 4 of
[launch_helios.md](../../launch_helios.md)):

```bash
ros2 launch low_level_control_pkg roboclaw_driver.launch.py     # 1. motors, muxes, collision monitor
ros2 launch sensor_fusion bringup.launch.py                     # 2. sensors + EKF
ros2 launch mapping_localization_pkg slam_toolbox.launch.py     # 4. exactly ONE map source
#   or: amcl_localization.launch.py map:=<path>.yaml
#   or: rtabmap.launch.py publish_tf_map:=true
ros2 launch navigation_pkg navigation.launch.py rviz:=true      # 5. Nav2
```

| Argument | Default | Effect |
|---|---|---|
| `params_file` | this package's `nav2_params.yaml` | Use an alternative param set |
| `autostart` | `true` | `false` leaves the servers unconfigured for manual transitions |
| `rviz` | `false` | Opens the navigation layout. Costs CPU; prefer a laptop |

### Sending a goal

| Way | Goes to |
|---|---|
| RViz **2D Goal Pose** tool | `/goal_pose`, read by `bt_navigator` |
| RViz **Nav2 Goal** tool | `navigate_to_pose` action |
| `rl_supervisor` (`/mission/goal_pose`) | `navigate_to_pose` when the RL policy is unavailable or fails |
| Command line | below |

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0}, \
   orientation: {w: 1.0}}}}"
```

### Safety

Nav2's output reaches the wheels only through the collision monitor and
`twist_mux` (see [`low_level_control_pkg`](../low_level_control_pkg/README.md)).
The joystick (priority 100) overrides Nav2 (autonomy, 10) while held, and the
e-stop outranks both. Nav2 has **no deadman**: `Ctrl+C` on its terminal stops
new commands, and the driver's `cmd_timeout` (0.5 s) ramps the wheels to a stop.

---

## Verify

**1. All five servers are active.**

```bash
ros2 lifecycle get /controller_server   # expect: active [3]
ros2 lifecycle get /planner_server
ros2 lifecycle get /bt_navigator
```

`Failed to bring up all requested nodes` from the lifecycle manager usually
means a missing transform: the costmaps block until `map -> odom -> base_link`
is complete.

**2. Costmaps are populated.**

```bash
ros2 topic hz /global_costmap/costmap     # ~1 Hz
ros2 topic hz /local_costmap/costmap      # ~2 Hz
```

An empty local costmap next to a visible `/scan` means `sensor_frame` or the
`observation_sources` topic is wrong.

**3. A plan is produced.**

```bash
ros2 topic echo /plan --once      # the global path
ros2 topic hz /local_plan         # MPPI's chosen trajectory, ~20 Hz
```

**4. Commands reach the driver.**

```bash
ros2 topic hz /cmd_vel_nav        # controller output
ros2 topic hz /cmd_vel_smoothed   # smoothed, into autonomy_mux
ros2 topic hz /cmd_vel_mux        # autonomy_mux output, into the collision monitor
ros2 topic hz /cmd_vel_safe       # collision_monitor output, into twist_mux
ros2 topic hz /cmd_vel            # twist_mux output, what the driver consumes
```

The first topic that stops publishing names the stage at fault. A silent
`/cmd_vel_safe` usually means the collision monitor is stopping the rover (an
obstacle in the box, or a sensor source gone silent).

**5. It turns to face its goal.** A goal directly to one side in open space
should give a rotation in place, then a straight drive, with no sideways slide.

---

## Known limitations

| Limitation | Consequence |
|---|---|
| RotationShim and `PoseProgressChecker` are unproven on the real rover | Configured and loading; watch the first real drives |
| The ZED sees ~110 deg forward; the laser sees 270 deg | Low obstacles to the side and behind are invisible, and MPPI's Omni model can strafe into them |
| Stereo near blind zone (~0.25 m) | Nothing low is seen right at the bumper; costmap memory covers most cases |
| Global costmap marks ZED points | RL follows the global route and never reads the local costmap, so low obstacles must be in the plan. Stereo noise the camera never looks at again stays marked until a costmap clear |
| slam_toolbox maps contain `/scan` only | Saved maps never hold low obstacles; paint permanent ones into the `.pgm` by hand |
| Glass and low-contrast surfaces | Missed by the laser, and often by stereo too |
| No path smoother | Paths stay grid-jagged; a `smoother_server` would need a custom behavior tree |
