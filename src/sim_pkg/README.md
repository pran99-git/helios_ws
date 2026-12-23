# sim_pkg

Gazebo simulation of the Helios rover, for testing the whole stack without the
hardware.

It replaces **only the hardware layer**: the motors, the Hokuyo and the ZED.
Everything above it is the rover's own code with its own config files, so
anything that runs here runs on the rover the same way.

## Architecture

```
  sim.launch.py  (replaces terminals 1 and 2 of launch_helios.md)
  ┌───────────────────────────────────────────────────────────────────┐
  │  Gazebo Harmonic                                                  │
  │   helios_lab.sdf    gpu_lidar ── rgbd_camera ── depth_camera ── imu│
  │   VelocityControl ◄── /sim/cmd_vel_body    OdometryPublisher ──┐  │
  └───────▲──────────────────────────┬─────────────────────────────┼──┘
          │ ros_gz_bridge            │ /scan  /zed/zed_node/...    │ /sim/ground_truth/odom
          │                          ▼                             ▼
  ┌───────┴────────────┐     (to the mappers, Nav2,        ┌──────────────┐
  │ sim_driver_node    │      RL, exploration)             │ vio_sim_node │
  │ RoboClaw stand-in  │                                   │ ZED VIO      │
  │ delay, ramp, slip  │──► roboclaw/wheel_encoders        └──────┬───────┘
  └───────▲────────────┘            │                             │ /zed/zed_node/odom
          │ /cmd_vel                ▼                             ▼
  ┌───────┴────────────┐   ┌─────────────────────┐   ┌──────────────────────────┐
  │ twist_mux + estop  │   │ wheel_odometry_node │   │ zed_odom_covariance_node │
  │ (real)             │   │ (real)              │   │ (real)                   │
  └────────────────────┘   └──────────┬──────────┘   └────────────┬─────────────┘
                                      └──────► EKF (real) ◄───────┘
                                       owns odom -> base_link, /odometry/filtered

  stack.launch.py  (replaces terminals 3 to 7)
     mapper + Nav2 + (RL | exploration with rl_supervisor) + joystick,
     the real launch files
```

| Layer | On the rover | In simulation |
|---|---|---|
| Motors | `roboclaw_driver` over serial | `sim_driver_node`, same node name and `roboclaw.yaml` |
| Laser | Hokuyo via `urg_node2` | Gazebo `gpu_lidar` on the URDF's `laser` frame |
| Camera | ZED 2i wrapper | Gazebo RGB-D, depth cloud and IMU, on the ZED topics |
| Visual odometry | ZED positional tracking | `vio_sim_node`: true twist plus noise |
| Both muxes, e-stop, collision monitor | real | real (`roboclaw_driver.launch.py driver:=false`), except sensors may be silent 3 s, not 1 s: under a full stack Gazebo renders the depth camera every ~2 s of sim time |
| Person detection | ZED object detection + `person_obstacles` | none: the collision monitor runs without its people source |
| Wheel odometry, covariance, EKF | real | real |
| Mappers, Nav2, RL, exploration | real | real |

Every node runs on simulated time (`/clock` from Gazebo). No config file in
the repo changes; `use_sim_time` is set by the two launch files.

## How the drive is simulated

Gazebo does not simulate the mecanum rollers. The body is driven kinematically
by `VelocityControl` with frictionless wheels, and `sim_driver_node` decides
what velocity it gets, the way the RoboClaws would:

```
 /cmd_vel ─► clamp ─► dead time ─► per-wheel counts/s ─► QPPS ceiling ─► ramp
                                   (roboclaw.mecanum_kinematics)          │
          roboclaw/wheel_encoders ◄── integrate counts ◄──────────────────┤
          /sim/cmd_vel_body       ◄── body twist x yaw_gain ◄─────────────┘
                                      (wheel_odometry.body_displacement)
```

The mixing and the forward kinematics are **imported from the packages that
run on the rover**, so the simulator cannot drift from them. Wheel odometry
therefore sees the same encoder counts it would see on the floor.

Wheels keep counting when the body is blocked, so pushing against an obstacle
makes wheel odometry drift exactly as it does on the rover.

## Parameters

`sim_driver_node` loads `low_level_control_pkg/config/roboclaw.yaml` first
(geometry, speed limits, ramp, `cmd_timeout`), then `config/sim_driver.yaml`:

| Parameter | Value | Unit | Why |
|---|---|---|---|
| `max_qpps` | 7590 | counts/s | Per-wheel ceiling, the value `teleop/speed_limits.py` measured |
| `yaw_gain` | 1.032 | ratio | Body turns 1.032x the wheel geometry; `wheel_odometry.yaml`'s `yaw_scale` corrects it |
| `command_delay` | 0.06 | s | Dead time; with the 5000 counts/s² ramp it gives the measured 160 ms lag |
| `sim_rate` | 50 | Hz | Drivetrain integration rate |

`vio_sim_node` (`config/vio_sim.yaml`):

| Parameter | Value | Unit | Why |
|---|---|---|---|
| `linear_noise` | 0.005 | m/s | White noise per twist sample |
| `angular_noise` | 0.005 | rad/s | White noise per yaw-rate sample |
| `seed` | -1 | | Random seed; -1 draws a fresh one each run |

Like the real wrapper, it publishes **zero twist covariance**, so the real
`custom_covariance` node is exercised too.

## Sensors

| Sensor | Gazebo topic | ROS topic | Rate | Frame |
|---|---|---|---|---|
| Laser, 1081 beams, 270° | `/sim/scan` | `/scan` | 40 Hz | `laser` |
| RGB | `/sim/zed/rgbd/image` | `/zed/zed_node/rgb/color/rect/image` | 15 Hz | `zed_left_camera_frame_optical` |
| Depth image | `/sim/zed/rgbd/depth_image` | `/zed/zed_node/depth/depth_registered` | 15 Hz | `zed_left_camera_frame_optical` |
| Point cloud | `/sim/zed/cloud/points` | `/zed/zed_node/point_cloud/cloud_registered` | 10 Hz | `zed_left_camera_frame` |
| IMU | `/sim/zed/imu` | `/zed/zed_node/imu/data` | 200 Hz | `zed_imu_link` |
| Ground truth | `/sim/ground_truth/odom` | same | 50 Hz | `sim_world` |

`urdf/helios_sim.urdf.xacro` includes the real `helios_description` model
unchanged and adds only the ZED's internal frames and the Gazebo plugins.

## The world

`worlds/helios_lab.sdf` is a 12 x 8 m lab split in two by a wall, with
features chosen to exercise each layer:

| Feature | Where (m) | Tests |
|---|---|---|
| 1.0 m doorway, orange frame | x 3, y 0 to 1 | Planning between rooms |
| Table and chair (thin legs) | (-1.6, 2.8), (-0.6, 2.9) | Thin obstacles the laser can miss |
| Low box, 0.10 m tall | (1.4, 1.0) | Below the laser plane; only the ZED cloud sees it |
| Two boxes, 0.70 m gap | x 5.5 | A squeeze the rover just fits |
| Chair in a corner | (8.45, 3.45) | A tight corner with thin legs |
| Crate, pillar, cabinet, bin | various | Clutter and RL clearance |

`maps/helios_lab.yaml` is the **exact** map of this world: the obstacles that
cross the laser's scan plane, rasterised from the SDF. AMCL uses it by
default, so a known-map test never inherits a SLAM run's errors. After
editing the world, regenerate it:

```bash
ros2 run sim_pkg world_to_map src/sim_pkg/worlds/helios_lab.sdf src/sim_pkg/maps/helios_lab
```

## Build

```bash
sudo apt install ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge   # once
cd ~/helios_ws
colcon build --symlink-install --packages-up-to sim_pkg
```

`--packages-up-to` also builds what the simulator imports or launches:
`low_level_control_pkg`, `wheel_odometry`, `custom_covariance`,
`sensor_fusion`, `mapping_localization_pkg`, `navigation_pkg` and
`rl_supervisor`. `rl:=true` additionally needs `rl_bridge`.

Unit tests for the drive model, the VIO model and the map rasteriser:

```bash
colcon test --packages-select sim_pkg && colcon test-result --verbose
```

## Run

**Use a separate ROS domain.** The simulator publishes `/cmd_vel`, and the
rover listens on domain 25. Put this in every simulation terminal:

```bash
source ~/helios_ws/install/setup.bash
export ROS_DOMAIN_ID=26 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

Then:

```bash
ros2 launch sim_pkg sim.launch.py                       # T1: world, robot, EKF
ros2 launch sim_pkg stack.launch.py rviz:=true          # T2: slam_toolbox + Nav2
```

`stack.launch.py` picks the layers:

| Argument | Default | Values | Starts |
|---|---|---|---|
| `mapper` | `slam_toolbox` | `slam_toolbox`, `amcl`, `rtabmap`, `none` | One mapper |
| `map` | `maps/helios_lab.yaml` | a map `.yaml` | AMCL's map |
| `nav` | `true` | | Nav2 |
| `rl` | `false` | | RL policy (`rl_bridge`) |
| `policy` | `rl_pkg/rl_sim/policies/tracker_v3.onnx` | an `.onnx` | The RL policy |
| `speed_scale` | `0.6` | 0 to 1 | RL output leash, 1.0 = 0.40 m/s |
| `explore` | `false` | | Frontier exploration and `rl_supervisor` (needs `slam_toolbox`) |
| `joy` | `false` | | Gamepad teleop |
| `rviz` | `false` | | RViz |

Refused at launch: `explore:=true` with `rl:=true` (exploration drives through
Nav2 via `rl_supervisor`), and `explore:=true` with a mapper other than
`slam_toolbox` or `none`. To add a layer to a running stack, start another
instance with `mapper:=none nav:=false`.

| Test | Command |
|---|---|
| Nav2 in an unknown room | `stack.launch.py`, then a Nav2 goal in RViz |
| RL on a known map | `stack.launch.py mapper:=amcl rl:=true` |
| RL in an unknown room | `stack.launch.py rl:=true` |
| Exploration | `stack.launch.py explore:=true` |
| Spawn elsewhere | `sim.launch.py x:=7.0 y:=-2.0 yaw:=3.14` |
| No Gazebo window | `sim.launch.py gui:=false` |
| Furnished house, no saved map | `sim.launch.py gui:=false world:=$(ros2 pkg prefix sim_pkg)/share/sim_pkg/worlds/small_house/small_house.world`, then `stack.launch.py mapper:=slam_toolbox rl:=true` |
| Test with a person source | `sim.launch.py people:=true`, plus something publishing `/zed/zed_node/obj_det/objects` and `person_obstacles` |

**The house world is not in git** (63 MB). Copy `small_house.world`,
`models/` and `photos/` from the `easynav_playground_kobuki_worlds` package
of EasyNavigation's `easynav_playgrounds` (MIT-0) into `worlds/small_house/`,
then rebuild. Its map, `maps/small_house.yaml`, is in git. Start the house
headless and open the window with `gz sim -g`: launching it with the GUI hangs.

Goals go to the same topics as on the rover:

| Goal for | Topic |
|---|---|
| Nav2 directly | `/goal_pose` (RViz **2D Goal Pose**) |
| The RL policy directly (`rl:=true`) | `/rl/goal_pose` |
| `rl_supervisor` (`explore:=true`) | `/mission/goal_pose`; exploration publishes here |

Drive by keyboard through the joystick input, which outranks every autonomy
layer:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_joy
```

AMCL starts at (0, 0, 0). If you spawn elsewhere, set its pose in RViz with
**2D Pose Estimate**.

## Stopping

Ctrl-C both terminals. `sim.launch.py` runs `gz sim` directly, so Gazebo exits
with it. Check that nothing is left before the next run, because a leftover
Gazebo keeps publishing `/clock` and corrupts the next run's time:

```bash
ps -eo pid,args | grep -E "gz sim|ros2 launch" | grep -v grep   # expect nothing
```

## Odometry against ground truth

Wheel odometry and the EKF, driven open-loop in the default world:

| Check | Truth | Wheel odometry | EKF |
|---|---|---|---|
| Forward 0.3 m/s, 3 s | 1.026 m | 1.026 m | 1.037 m |
| Strafe 0.2 m/s, 3 s | 0.680 m | 0.680 m | 0.682 m |
| Spin 0.5 rad/s, 4 s | 127.7° | 127.7° | 127.8° |
| Arc 0.3 m/s + 0.3 rad/s, 4 s | 1.221 m, 78.1° | 1.221 m, 78.1° | 1.233 m, 78.3° |

## Limitations

| Limitation | Effect |
|---|---|
| No roller physics | Slip is a fixed yaw gain; strafing is perfect |
| Kinematic base | The rover does not tip, bounce or wheelspin |
| Synthetic images | Cameras see flat-shaded Gazebo rendering, not a real room |
| VIO is true twist + white noise | No tracking loss, no feature-poor drift |
| Depth cloud slows under load | With Gazebo at full CPU the cloud drops to about 5 Hz, and the RL policy falls back to the laser alone while it is stale |
| One world | Add more under `worlds/` and pass `world:=` |
