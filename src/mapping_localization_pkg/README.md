# mapping_localization_pkg

Builds the map, finds the rover inside a saved map, and picks where to drive to
map more. Everything that owns the `map → odom` transform lives here.

**Read [the root README](../../README.md) first** for the system overview, and
[launch_helios.md](../../launch_helios.md) for the full end-to-end bringup.

---

## What it is for

SLAM (Simultaneous Localisation And Mapping) places each sensor reading using
odometry, refines the placement by matching it against the map so far, and
publishes the accumulated correction as `map → odom`:

```
map ──[this package]──► odom ──[EKF]──► base_link ──[URDF]──► sensors
```

`odom → base_link` (from the EKF) is smooth but drifts. `map → odom` absorbs the
drift and jumps on **loop closure**, when the rover recognises a place it has
seen before.

**Only one node may publish `map → odom` at a time.**

---

## Architecture

```
                 perception_pkg (sensor_fusion/bringup.launch.py)
        /scan    /zed/... RGB-D + IMU    /odometry/filtered, odom → base_link
          │                │                         │
          ▼                ▼                         ▼
 ┌─────────────────────────────────────────────────────────────────────┐
 │ mapping_localization_pkg                                            │
 │                                                                     │
 │  slam_toolbox/ ──► /map, map → odom          (2D, default mapper)   │
 │  rtabmap/      ──► .db, /rtabmap/map, map → odom only if asked (3D) │
 │  localization/ ──► AMCL over a saved .pgm: /map, map → odom         │
 │                    + amcl_recovery (drives via Nav2 behaviors)      │
 │  exploration/  ◄── /map                                             │
 │                ──► /exploration/frontiers, /exploration/frontier_edges
 │                ──► /mission/goal_pose                               │
 └─────────────────────────────────────────────────────────────────────┘
          │                                  │
          ▼                                  ▼
   navigation_pkg (Nav2 costmaps,     rl_supervisor (RL policy, else Nav2)
   planner, behaviors)                cosmos_bridge (reads the frontiers)
```

| Folder | Question it answers | Writes a map? | Publishes `map → odom`? |
|---|---|---|---|
| `slam_toolbox/` | What does this place look like? (2D) | yes | yes |
| `rtabmap/` | What does this place look like? (3D) | yes | only with `publish_tf_map:=true` |
| `localization/` | Where am I in a map I already have? | no, read-only | yes |
| `exploration/` | Where should I drive to see more? | no, reads `/map` | no |

Only one of the first three may own `map → odom`. The one supported pairing is
`slam_toolbox` + `rtabmap` with RTAB-Map's default `publish_tf_map:=false`.
`exploration/` runs **on top of** `slam_toolbox` in mapping mode.

Both mappers and AMCL are upstream packages; this package holds their config and
launch wiring. The Python here covers the two jobs no upstream node does:
`amcl_recovery` (re-localizing without a human) and `exploration/` (choosing a
destination).

### Upstream and downstream

| Direction | Package | What flows |
|---|---|---|
| Upstream | [`sensor_fusion`](../perception_pkg/sensor_fusion/README.md) | `/scan`, ZED topics, `/odometry/filtered`, `odom → base_link` |
| Upstream | [`helios_description`](../helios_description/README.md) | Sensor mount offsets (directly affect map quality) |
| Downstream | [`navigation_pkg`](../navigation_pkg/README.md) | Consumes `/map` and `map → odom`; hosts the costmaps and behaviors `amcl_recovery` uses |
| Downstream | [`rl_supervisor`](../rl_pkg/rl_supervisor/README.md) | Receives exploration goals on `/mission/goal_pose` |
| Downstream | [`cosmos_pkg`](../cosmos_pkg/README.md) | `cosmos_bridge` reads `/exploration/frontiers` and `/exploration/frontier_edges` |

---

## Files

```
slam_toolbox/
  launch/slam_toolbox.launch.py   slam_toolbox in mapping or localization mode, auto-activated
  config/slam_toolbox.yaml        Solver, scan matcher, loop closure
  rviz/slam.rviz                  RViz layout (also used by AMCL)
  scripts/save_slam.sh            Saves .pgm + .yaml and .posegraph + .data under one name
  maps/                           Saved 2D maps (gitignored)
rtabmap/
  launch/rtabmap.launch.py        Wraps rtabmap_launch with this robot's topics and settings
  rviz/rtabmap.rviz               RViz layout for the 3D map
  scripts/save_rtabmap.sh         Exports a run to .pgm + .yaml and _cloud.ply
  maps/                           Run databases (gitignored)
localization/
  launch/amcl_localization.launch.py  map_server + AMCL + lifecycle manager + amcl_recovery
  config/amcl.yaml                Particle filter, motion model, recovery thresholds
  amcl_recovery.py                Costmap ray casting, heading choice, lift and convergence tests. No ROS
  amcl_recovery_node.py           Thin ROS adapter
  scripts/amcl_convergence.py     Measures time-to-converge from /amcl_pose
  test/test_amcl_recovery.py      10 tests
exploration/
  launch/exploration.launch.py    Starts frontier_detector and goal_selector
  config/exploration.yaml         Detection thresholds and scoring weights
  frontier_detection.py           Grid in, ranked frontier poses out. No ROS
  frontier_node.py                Thin ROS adapter
  goal_selection.py               Scoring, rejection memory, attempt timeout. No ROS
  goal_selector_node.py           Thin ROS adapter
  test/                           62 tests over both domain modules
```

`CMakeLists.txt` installs each folder's `launch/`, `config/` and `rviz/`
explicitly and never `maps/` or `scripts/`. RTAB-Map databases run to gigabytes,
and `PATTERN ... EXCLUDE` is ignored under `--symlink-install`, so listing
subdirectories is the only way to keep maps out of `install/` in both build
modes. Launch files and save scripts read and write `maps/` in the **source
tree**, so run outputs survive a rebuild. Run the scripts from their source path,
not via `ros2 run`.

---

## Build and test

```bash
sudo apt install ros-jazzy-slam-toolbox ros-jazzy-rtabmap-ros \
                 ros-jazzy-nav2-map-server ros-jazzy-nav2-amcl \
                 ros-jazzy-nav2-lifecycle-manager
cd ~/helios_ws
colcon build --packages-select mapping_localization_pkg --symlink-install
source install/setup.bash
colcon test --packages-select mapping_localization_pkg && colcon test-result --verbose
```

`nav2_bringup` is not needed: the AMCL launch file starts its nodes directly.
The Python nodes install flat into `lib/mapping_localization_pkg/` beside the
domain modules they import.

Every mode below needs the sensing layer first:

```bash
ros2 launch sensor_fusion bringup.launch.py
```

---

## slam_toolbox: 2D laser SLAM

Consumes `/scan` and `odom → base_link`. Publishes `/map`
(`nav_msgs/OccupancyGrid`) and `map → odom`. **Start here**: it is light, and its
`.pgm` is what Nav2 and AMCL read.

```bash
ros2 launch mapping_localization_pkg slam_toolbox.launch.py [rviz:=true]
```

slam_toolbox is a lifecycle node that does not self-activate on this build, so
the launch file configures and activates it with event handlers.

| Argument | Default | Effect |
|---|---|---|
| `rviz` | `false` | Open RViz with `rviz/slam.rviz` |
| `localization` | `false` | Run `localization_slam_toolbox_node` against a saved pose graph |
| `map_file_name` | empty | Pose-graph prefix without extension. Required with `localization:=true` |
| `map_start_pose` | `[0.0, 0.0, 0.0]` | Start pose `[x, y, yaw]` in localization mode |
| `map_start_at_dock` | `false` | Start where the map was begun, instead of `map_start_pose` |

### Key parameters (`config/slam_toolbox.yaml`)

| Parameter | Value | Meaning |
|---|---|---|
| `resolution` | 0.05 | m per map cell |
| `max_laser_range` | 10.0 | m, the UST-10LX usable range |
| `map_update_interval` | 2.0 | s between `/map` publications |
| `minimum_travel_distance` | 0.05 | m of translation before a scan is processed |
| `minimum_travel_heading` | 0.2 | rad of rotation before a node is added |
| `minimum_time_interval` | 0.2 | s floor between processed scans (bounds CPU) |
| `transform_timeout` | 0.5 | s to wait for `odom → base_link` |
| `scan_queue_size` | 20 | Scans buffered while the mapper is busy |
| `do_loop_closing` | true | Correct drift on revisit |
| `loop_search_maximum_distance` | 3.0 | m searched for loop candidates |
| `loop_match_minimum_chain_size` | 20 | Nodes a loop candidate must span |
| `loop_match_minimum_response_coarse` / `_fine` | 0.50 / 0.60 | Match scores a loop closure must reach |

- **Loop closure is strict because corridors repeat.** With the looser
  defaults (10 nodes, 0.35 / 0.45) a straight corridor matched itself a few
  metres off and the map jumped ~2.8 m. Replaying the same recording with the
  values above gives a clean map:

  ![Live run, replay with old settings, replay with strict settings](../../docs/assets/slam_corridor_replay.png)

  Stricter matching also accepts fewer real closures, so drift on long runs
  that never revisit a place is corrected later.

- **`minimum_travel_distance` gates on translation only.** At the upstream 0.2 m
  an in-place rotation processes no scans and `map → odom` freezes silently.
  0.05 m keeps rotation mapped.
- **`Message Filter dropping message ... queue is full`** is a queue-capacity
  eviction. Raise `scan_queue_size`, not `transform_timeout`.
- The solver and scan-matcher blocks are close to upstream defaults. A bad map
  is almost always odometry or sensor mounting, not these.

### Saving a map

Run while slam_toolbox is **still up** (both halves are live captures):

```bash
~/helios_ws/src/mapping_localization_pkg/slam_toolbox/scripts/save_slam.sh lab_corridor
```

| Output | What it is | Who reads it |
|---|---|---|
| `slam_toolbox_<name>.pgm` + `.yaml` | Rendered occupancy grid | AMCL, Nav2 costmaps, map viewers |
| `slam_toolbox_<name>.posegraph` + `.data` | Full SLAM session: nodes, scans, constraints | slam_toolbox only (resume, extend, localize) |

Neither pair can be regenerated from the other, so both are written by default.
No name means a timestamp. `--map-only` / `--graph-only` write one pair. The
script refuses to overwrite, and refuses to keep an empty pose graph (which
would crash `localization_slam_toolbox_node` on load).

### Reusing a pose graph

```bash
ros2 launch mapping_localization_pkg slam_toolbox.launch.py \
    localization:=true \
    map_file_name:=<path>/slam_toolbox_lab_corridor \
    map_start_pose:="[0.0, 0.0, 0.0]"
```

To localize against the `.pgm` instead, use [AMCL](#localization-amcl-in-a-saved-map).

### Verify

```bash
ros2 lifecycle get /slam_toolbox          # must print: active [3]
ros2 topic hz /map                        # every ~2 s
ros2 run tf2_ros tf2_echo map odom        # updating
ros2 topic hz /scan                       # inputs arriving
ros2 run tf2_ros tf2_echo odom base_link
```

In RViz (Fixed Frame `map`): live scan points should sit **on** mapped walls,
a driven loop should overlay itself (two parallel copies of a wall means loop
closure did not fire), and straight walls should stay straight.

---

## rtabmap: 3D RGB-D + laser SLAM

Consumes ZED RGB-D (`/zed/zed_node/rgb/color/rect/image`,
`/zed/zed_node/depth/depth_registered`), the ZED IMU, `/scan` and
`/odometry/filtered`. Writes one `.db` per run; optionally publishes `map → odom`.

```bash
ros2 launch mapping_localization_pkg rtabmap.launch.py [run_name:=garage_test]
```

It reuses the EKF odometry (`visual_odometry: false`) rather than running a
second pose estimator. The `.db` **is** the 3D map: keyframes, pose graph, loop
closures and occupancy grid. Inspect it offline with `rtabmap-databaseViewer`.

| Argument | Default | Effect |
|---|---|---|
| `publish_tf_map` | `false` | Own `map → odom`. Keep false while slam_toolbox runs |
| `localization` | `false` | Localize against a saved database instead of mapping |
| `run_name` | timestamp | Database becomes `rtabmap/maps/rtabmap_<run_name>.db` |
| `database_path` | derived | Full path override |
| `map_topic` | `map` (→ `/rtabmap/map`) | Pass `/map` when Nav2 should use RTAB-Map's grid |
| `initial_pose` | empty | `"x y z roll pitch yaw"` in localization mode. Empty resumes the last pose |
| `rtabmap_viz` | `false` | RTAB-Map GUI. Do not use live (see below) |
| `rviz` | `false` | RViz with `rviz/rtabmap.rviz` |
| `wait_for_transform` | 0.5 | s to wait for TF |
| `sync_queue_size` | 30 | Sync buffer for RGB-D + laser + odometry |

### Internal settings (passed via `args`)

| Parameter | Value | Why |
|---|---|---|
| `Optimizer/Strategy` | 2 | GTSAM pose-graph optimizer |
| `Reg/Strategy` | 2 | VisIcp: register on vision and laser |
| `RGBD/NeighborLinkRefining` | true | Refine sequential links with ICP |
| `Optimizer/Robust` | false | Graph-level outlier rejection off |
| `RGBD/OptimizeMaxError` | 0 | Loop-closure error rejection off |
| `Optimizer/GravitySigma` | 0.3 | Roll/pitch constraint from the IMU |
| `Grid/Sensor` | 0 | Occupancy grid from the laser (270°), not the camera (~110°) |
| `Grid/RangeMax` | 10.0 | m; must be explicit or RTAB-Map defaults to 5 m |
| `Mem/SaveDepth16Format` | true | Store depth as 16-bit mm, compressed with RVL |

Launch also sets `rgbd_sync: true`, `approx_sync_max_interval: 0.02` and
`odom_sensor_sync: true`, which drop mismatched RGB/depth pairs instead of
pairing them across frames (the cause of `Not enough inliers 0/20` bursts while
turning).

Settings that are easy to undo by accident:

- **Both rejection mechanisms are off on purpose.** ICP-refined neighbour links
  report overconfident covariance, so with rejection on the optimizer discards
  correct loop closures instead of spreading the error. Outlier protection lives
  in the front end (PnP RANSAC, `Vis/MinInliers` 20). If a false closure ever
  corrupts a map, raise `Vis/MinInliers` before re-enabling either.
- **`Optimizer/GravitySigma` needs both** `imu_topic` here and
  `sensors.publish_imu_tf` on the ZED side, or the graph has no gravity links and
  the EKF's flat `two_d_mode` assumption fights the 6-DoF visual closures.
- **`Mem/SaveDepth16Format` pairs with** `depth.openni_depth_mode: true` in
  [`zed_custom_tuning`](../perception_pkg/camera/zed_custom_tuning/config/zed_overrides.yaml).
  Together they avoid a per-frame depth conversion and cut storage by about 3x.

### Saving a run

**Ctrl+C already saves the `.db`.** Never `kill -9`: SIGKILL skips the save.
`save_rtabmap.sh` only exports formats other tools can open:

| Output | Read by | When to run |
|---|---|---|
| `rtabmap_<name>.pgm` + `.yaml` | AMCL, Nav2 | **Before** Ctrl+C (live capture of `/rtabmap/map`) |
| `rtabmap_<name>_cloud.ply` | CloudCompare, Meshlab | **After** Ctrl+C (exported from the `.db`) |

```bash
S=~/helios_ws/src/mapping_localization_pkg/rtabmap/scripts
$S/save_rtabmap.sh lab_run --map-only      # rtabmap RUNNING
$S/save_rtabmap.sh lab_run --cloud-only    # rtabmap STOPPED
```

`--db <path>` picks a database other than the newest in `maps/`. The cloud
export keeps depth within 4 m and strips stereo flying pixels with a
radius-outlier filter (`--noise_radius 0.05 --noise_k 5`).

### Limits

- **Do not run `rtabmap_viz` live.** It pushes the Jetson past real time
  (per-frame time roughly doubles and frames are dropped). Use
  `rtabmap-databaseViewer` on the saved `.db`, or run RViz on a laptop on the
  same `ROS_DOMAIN_ID`.
- In RViz, `MapCloud` is the expensive display; untick it if needed. `MapGraph`
  shows loop closures in red, the quickest health check.

### Verify

- No continuous `Could not convert rgb/depth msgs` (overload or late TF) or
  `Did not receive data since 5 seconds` (an input is missing).
- The `.db` in `rtabmap/maps/` grows well past a few hundred KB.
- In `rtabmap-databaseViewer` the graph is one connected chain with loop
  closures on revisited areas.

---

## localization: AMCL in a saved map

Reuses a `.pgm` + `.yaml` and works out where the rover is in it. The map is
read-only.

```bash
ros2 launch mapping_localization_pkg amcl_localization.launch.py \
    map:=$PWD/src/mapping_localization_pkg/slam_toolbox/maps/<name>.yaml \
    rviz:=true
```

| Node | Job |
|---|---|
| `map_server` | Serves the `.pgm` on `/map` |
| `amcl` | Particle filter; publishes `map → odom`, `/amcl_pose`, `/particlecloud` |
| `lifecycle_manager_localization` | Activates `map_server` and `amcl` |
| `amcl_recovery` | Drives the rover until AMCL converges, with no operator |

| Argument | Default | Effect |
|---|---|---|
| `map` | required | Path to the map `.yaml` |
| `rviz` | `false` | Open RViz with `slam_toolbox/rviz/slam.rviz` |
| `autostart` | `true` | Activate map_server and amcl automatically |
| `recovery` | `true` | Start `amcl_recovery` |

### Key AMCL parameters (`config/amcl.yaml`)

| Parameter | Value | Why |
|---|---|---|
| `robot_model_type` | `OmniMotionModel` | Mecanum base can strafe; the differential model treats strafe as noise |
| `alpha1-4` / `alpha5` | 0.1 / 0.2 | Strafe is the least trustworthy odometry axis, so lateral noise is largest |
| `z_hit` / `z_rand` | 0.8 / 0.2 | Sharper likelihood field than Nav2's 0.5 / 0.5, so wrong particles resample away |
| `sigma_hit` | 0.15 | m, match window width |
| `update_min_d` / `update_min_a` | 0.10 / 0.10 | m / rad of motion per filter update. A stationary rover never updates |
| `min_particles` / `max_particles` | 500 / 5000 | Cloud size bounds |
| `set_initial_pose` | true | Publishes `map → odom` from the start so Nav2 can activate. The seeded pose is not real (see below) |

If something regresses, revert `update_min_*` first (the only one that costs
CPU), then the alphas, then `z_rand` (toward 0.3 only for heavy clutter).

### Starting pose

By default `amcl_recovery` handles it (next section). By hand:

- **RViz "2D Pose Estimate"**: click the position, drag the heading.
- **`ros2 service call /reinitialize_global_localization std_srvs/srv/Empty`**:
  scatter particles over the whole map, then drive.

Heading is less forgiving than position: about ±0.5 rad of yaw error recovers,
90° usually does not.

### amcl_recovery: re-localizing without a human

```
  cold start (seeded pose is invented)            ─┐
  covariance bad for lost_confirm_time (5 s)       │
  no /amcl_pose for pose_timeout (30 s)            ├─► recovery
  carried (wheels still, camera moving), set down ─┘
                         │
                         ▼
         ┌──► survey: spin survey_yaw (pi) in place
         │        │
         │    converged? ──yes──► back to monitoring
         │        │ no
         │    rank 36 headings by clearance in the LOCAL costmap
         │    turn and drive one leg (Nav2 spin / drive_on_heading)
         └────────┘  up to max_legs (12)
                         │
                         ▼
         scatter globally (skipped if already scattered), explore again
                         │
                         ▼
         still lost: wait cooldown (30 s), retry
```

- **Cold start scatters first**: the seeded pose carries near-zero covariance it
  has no evidence for. Set `scatter_on_startup: false` to trust the saved pose.
- **Mid-run loss explores first** and scatters only if that fails, so AMCL's
  partial information is not thrown away.
- **Lift detection is independent of AMCL.** A carried rover may produce no AMCL
  update at all, so the last `/amcl_pose` still reads converged. Wheels still
  while the camera reports motion is a signature normal driving never produces.
  It triggers on **touchdown**, so wheels never spin in someone's hands.
- **During a recovery leg**, wheels turning while the camera sees no motion
  (lifted while driving, or no traction) cancels the leg.
- **It steers by the local costmap** (odom frame, live laser, never reads `/map`),
  which stays correct while the pose is wrong. Collision checking is Nav2's:
  `spin` and `drive_on_heading` simulate ahead and abort with `COLLISION_AHEAD`.
  No new `/cmd_vel` publisher is added.

> **Needs Nav2 running** (local costmap and behavior server). Without it the node
> stays passive and logs why.

> **The rover drives itself with no deadman.**
> `ros2 service call /amcl_recovery/abort std_srvs/srv/Trigger` cancels a
> recovery, `/amcl_recovery/relocalize` forces one, and `recovery:=false` or
> `enabled: false` turns it off.

> **AMCL can converge confidently to the wrong place**, roughly 1 cold start in
> 5 on the lab map. The wrong pose reports the same small covariance as a right
> one, and the convergence test has no sustain or minimum-travel requirement, so
> software cannot tell them apart. Check the scan overlay in RViz before
> trusting a fresh localization.

| Parameter | Value | Controls |
|---|---|---|
| `enabled` | true | Recovery on or off |
| `lost_position_std` / `lost_yaw_std` | 0.60 m / 0.40 rad | Enter-lost thresholds |
| `max_position_std` / `max_yaw_std` | 0.25 m / 0.15 rad | Converged thresholds (tighter, for hysteresis) |
| `lost_confirm_time` | 5.0 s | How long lost before acting |
| `pose_timeout` | 30.0 s | Silence from `/amcl_pose` that counts as lost |
| `cooldown` | 30.0 s | Gap between attempts |
| `max_legs` | 12 | Legs per attempt before escalating |
| `scatter_on_startup` | true | Discard the seeded pose once |
| `lift_detection_enabled` | true | Lift and traction-loss checks |
| `lift_max_wheel_speed` / `lift_min_visual_speed` | 0.02 / 0.15 m/s | Lift: wheels still, camera moving |
| `slip_min_wheel_speed` / `slip_max_visual_speed` | 0.12 / 0.03 m/s | Traction loss during a leg |
| `lift_confirm_time` | 1.0 s | Disagreement held this long counts |
| `survey_yaw` | pi rad | Opening spin |
| `leg_distance` / `leg_speed` | 1.5 m / 0.3 m/s | Per leg (`roboclaw.yaml` ceiling is 0.40 m/s) |
| `safety_margin` | 0.45 m | Clearance beyond the leg; matches Nav2 `inflation_radius` |
| `retrace_penalty` | 1.5 m | Stops ping-ponging along one corridor |

### Measuring convergence

```bash
# start BEFORE AMCL, drive or let recovery drive, then Ctrl+C
python3 src/mapping_localization_pkg/localization/scripts/amcl_convergence.py [--csv run_a.csv]
```

Reports time-to-converge from `/amcl_pose` using the same thresholds as
`amcl_recovery`. Change one parameter at a time and compare.

---

## Exploring an unknown space

Nav2 has a planner and a controller but nothing that chooses a destination.
`exploration/` does: it reads the growing `/map` and publishes one goal at a
time. It publishes no transform and drives nothing itself.

```
/map ──► frontier_detector ──► /exploration/frontiers (PoseArray) ──► goal_selector
(slam_toolbox)            └──► /exploration/frontier_edges                │
                          └──► /exploration/frontier_markers               ▼
                                                                /mission/goal_pose
                                                                          │
                                                                          ▼
                                                      rl_supervisor ─► RL policy, else Nav2
```

### Run

slam_toolbox must be in **mapping** mode, not AMCL: exploration needs a map that
grows.

```bash
ros2 launch low_level_control_pkg roboclaw_driver.launch.py
ros2 launch sensor_fusion bringup.launch.py
ros2 launch mapping_localization_pkg slam_toolbox.launch.py
ros2 launch navigation_pkg navigation.launch.py
ros2 launch rl_supervisor rl_supervisor.launch.py
ros2 launch mapping_localization_pkg exploration.launch.py
```

| Argument | Default | Effect |
|---|---|---|
| `goal_topic` | `/mission/goal_pose` | Must be read by `rl_supervisor` or `rl_bridge`. **Never `/goal_pose`**: Nav2 ignores the NaN cancel the selector sends, so a cancelled goal keeps driving |
| `selector` | `true` | `false` runs only the detector, for `cosmos_bridge`, which chooses among the frontiers itself |
| `start_enabled` | `true` | `false` waits for `/exploration/enable` |
| `params_file` | `config/exploration.yaml` | Alternative parameter set |

If nothing subscribes to the goal topic, the selector warns every 30 s
(`is rl_supervisor running?`).

```bash
ros2 topic pub -t 4 -r 2 /exploration/enable std_msgs/msg/Bool "{data: false}"   # pause
ros2 topic echo /exploration/frontier_status
ros2 topic echo /exploration/selector_status
```

In RViz, a **MarkerArray** on `/exploration/frontier_markers` shows each frontier
as an arrow; longer and greener means wider.

### How a frontier is found

A frontier cell is free space with an unknown 4-connected neighbour. Walls
exclude themselves (the cell beside a wall neighbours the wall, not the unknown
behind it), and the 4-connected test avoids leaking through wall corners.
Frontier cells are clustered 8-connected, and each cluster becomes one pose:

| Step | Parameter | Why |
|---|---|---|
| Drop small clusters | `min_edge` 0.50 m | Narrower than the 0.38 m rover is impassable or scan noise |
| Keep cells clear of obstacles | `min_clearance` 0.30 m, `require_clearance` true | The pose must be somewhere the rover can stand |
| Take the cell nearest the centroid | | Puts the pose mid-opening |
| Face the nearby unknown | | Rover arrives looking at unexplored space |

Detection runs every `detect_period` (2.0 s, matching `map_update_interval`) and
keeps at most `max_frontiers` (40). The map border is padded so its edge is not
read as an obstacle.

### How the next goal is chosen

The selector **commits** to one frontier, so it never oscillates between two
equal openings. Candidates are scored on terms normalised to about 0..1:

| Term | Weight | Meaning |
|---|---|---|
| Information | +1.00 | Wider opening reveals more map |
| Travel | -0.60 | Nearer is cheaper (saturates at `range_cap` 12 m) |
| Turning | -0.25 | A frontier behind the rover costs a turn first |
| Rejection | -1.50 | Already tried and failed nearby |

| Outcome | Counts as | Then |
|---|---|---|
| Within `arrival_radius` (0.60 m) | success | choose the next |
| Frontier mapped away | success | choose the next |
| Less than `attempt_progress` (0.30 m) closing in `attempt_window` (25 s) | failure | record a rejection, cancel, choose another |

Rejections **decay** instead of blacklisting: each halves every
`rejection_half_life` (90 s) and fades with distance over `rejection_radius`
(1.0 m). When even the best frontier is rejected above `retry_penalty` (0.50),
the selector holds instead of retrying the same spot. Frontiers closer than
`min_select_range` (0.80 m) are not selectable.

---

## Map storage

| Path | Holds | In git? |
|---|---|---|
| `slam_toolbox/maps/` | `.pgm` + `.yaml`, `.posegraph` + `.data` | Folder only (`.gitkeep`) |
| `rtabmap/maps/` | `.db` databases and exports (`.pgm`, `.yaml`, `_cloud.ply`) | Folder only (`.gitkeep`) |
