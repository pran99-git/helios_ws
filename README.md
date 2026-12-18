# Helios

**Project page, with every run playable in the browser: [pran99-git.github.io/helios_ws](https://pran99-git.github.io/helios_ws/)**

<p align="center">
  <a href="https://pran99-git.github.io/helios_ws/#reel">
    <img src="docs/media/helios_highlights.webp" width="100%"
         alt="Helios driving itself through a lab beside the RViz view of its map, planned path, costmap and onboard camera">
  </a>
  <br>
  <sub>Helios driving itself to goals with Nav2: the rover on the left, what it sees and plans on the right.
  Preview sped up. <a href="https://pran99-git.github.io/helios_ws/#reel">Watch the full highlight reel</a>.</sub>
</p>

Helios is a four-wheeled **mecanum rover** that maps an indoor space with a 2D
laser scanner and a stereo camera, works out where it is inside that map, and
drives itself to a goal while steering around obstacles. A Bluetooth game
controller can take over at any moment.

The whole thing runs on a single onboard computer, an **NVIDIA Jetson AGX
Orin**, running **ROS 2 Jazzy**. There is no off-board machine: you SSH into the
rover, or plug a monitor into it, and everything runs there.

*New to this repo? Read this file top to bottom first. It explains what the
robot is and how the software fits together. The per-package READMEs linked at
the bottom are reference material that assumes you have read this.*

---

## What it does today

| Works | Status |
|---|---|
| Drive by joystick | Yes |
| Wheel odometry (position from wheel rotation) | Yes |
| Fused odometry (wheels + camera + IMU) | Yes |
| 2D map from the laser scanner | Yes |
| 3D map from the camera + laser | Yes, quality still being tuned |
| Localize in a map it already has | Yes (AMCL), and it re-localizes itself |
| Drive itself to a goal | Yes (Nav2), driving style still being tuned |
| Slow or stop autonomy near obstacles and people | Yes (collision monitor + ZED person detection) |
| Emergency stop | Yes, latching, from a gamepad button |
| Drive to a goal with a learned RL policy | Runs on a known map with Nav2 as fallback; does not avoid obstacles itself |
| Explore an unknown room on its own | Yes, on the rover with live mapping ("explore the room"); also verified in simulation |
| Drive to a target given as words or a photo | Typed goals work on the rover (Cosmos3-Edge), see [Tell it where to go](#tell-it-where-to-go); photo goals in testing; voice untested with a real microphone |

---

## See it drive

Every run below is autonomous: a goal is set in RViz, and Nav2 plans the route
and drives it, using the laser and camera to avoid obstacles along the way.
Previews are sped up; click any one for the full video.

<table>
  <tr>
    <td width="50%" align="center">
      <a href="docs/media/run_start_to_goal_box_course.mp4"><img src="docs/media/run_start_to_goal_box_course.webp" width="100%" alt="Start to goal through a box course"></a>
      <br><b>Start to goal, box course</b>
    </td>
    <td width="50%" align="center">
      <a href="docs/media/run_overhead_view_of_the_box_course.mp4"><img src="docs/media/run_overhead_view_of_the_box_course.webp" width="100%" alt="Overhead view of the box course"></a>
      <br><b>The box course from overhead</b>
    </td>
  </tr>
  <tr>
    <td align="center">
      <a href="docs/media/run_through_the_chairs_to_the_x.mp4"><img src="docs/media/run_through_the_chairs_to_the_x.webp" width="100%" alt="Through the chairs to the X"></a>
      <br><b>Through the chairs to the X</b>
    </td>
    <td align="center">
      <a href="docs/media/run_aisle_to_desk.mp4"><img src="docs/media/run_aisle_to_desk.webp" width="100%" alt="Aisle to desk"></a>
      <br><b>Aisle to desk</b>
    </td>
  </tr>
  <tr>
    <td align="center">
      <a href="docs/media/run_around_the_cabinet.mp4"><img src="docs/media/run_around_the_cabinet.webp" width="100%" alt="Around the cabinet"></a>
      <br><b>Around the cabinet</b>
    </td>
    <td align="center">
      <a href="docs/media/run_around_the_lab_bench.mp4"><img src="docs/media/run_around_the_lab_bench.webp" width="100%" alt="Around the lab bench"></a>
      <br><b>Around the lab bench</b>
    </td>
  </tr>
  <tr>
    <td align="center">
      <a href="docs/media/run_box_and_chair_gap.mp4"><img src="docs/media/run_box_and_chair_gap.webp" width="100%" alt="Through the gap between a box and a chair"></a>
      <br><b>The box-and-chair gap</b>
    </td>
    <td align="center">
      <a href="docs/media/run_between_a_box_and_a_pc_tower.mp4"><img src="docs/media/run_between_a_box_and_a_pc_tower.webp" width="100%" alt="Between a box and a PC tower"></a>
      <br><b>Between a box and a PC tower</b>
    </td>
  </tr>
</table>

**Reading the RViz panel:** grey is the map, the green line is the
planned path, the yellow square is the robot's footprint, orange dots are live
laser returns, and the magenta-to-cyan band is the costmap: obstacles plus the
safety margin the planner keeps away from them. The inset is the ZED camera.

---

## Tell it where to go

<p align="center">
  <a href="https://pran99-git.github.io/helios_ws/#goals">
    <img src="docs/media/helios_text_goals.webp" width="100%"
         alt="Helios driving to targets typed in plain words: the phone view on the left, RViz and the rover camera on the right, with the typed command and when the rover reached it">
  </a>
  <br>
  <sub>Typed goals on 17 December 2026, each a single take. Preview sped up.
  <a href="https://pran99-git.github.io/helios_ws/#goals">Watch the full reel</a>.</sub>
</p>

Type a target and the rover goes to it:

```bash
ros2 run cosmos_bridge send_goal go to the red chair
```

`cosmos_bridge` asks Cosmos3-Edge, running on the Orin, where the target is in
the current camera frame, puts that point on the map with depth, and hands a
goal 0.6 m short of it to `rl_supervisor`. In these runs the map was built live
by slam_toolbox as the rover drove. How it works and what the reasoner is and
is not trusted with: [`cosmos_pkg`](src/cosmos_pkg/README.md).

<table>
  <tr>
    <td width="50%" align="center">
      <a href="docs/media/goal_red_chair.mp4"><img src="docs/media/goal_red_chair.webp" width="100%" alt="The rover driving to the red chair"></a>
      <br><b>"go to the red chair"</b>
    </td>
    <td width="50%" align="center">
      <a href="docs/media/goal_helmet.mp4"><img src="docs/media/goal_helmet.webp" width="100%" alt="The rover driving to a bike helmet on the floor"></a>
      <br><b>"go to the helmet"</b>
    </td>
  </tr>
  <tr>
    <td align="center">
      <a href="docs/media/goal_cabinet.mp4"><img src="docs/media/goal_cabinet.webp" width="100%" alt="The rover driving to the filing cabinet at the end of an aisle"></a>
      <br><b>"go to the cabinet in the front"</b>
    </td>
    <td align="center">
      <a href="docs/media/goal_trash_cans.mp4"><img src="docs/media/goal_trash_cans.webp" width="100%" alt="The rover turning to find the recycling bins, then driving to them"></a>
      <br><b>"go to the trash cans"</b>
    </td>
  </tr>
  <tr>
    <td align="center">
      <a href="docs/media/goal_person.mp4"><img src="docs/media/goal_person.webp" width="100%" alt="The rover driving to a person and stopping short of them"></a>
      <br><b>"go to the person"</b>
    </td>
    <td align="center">
      <a href="docs/media/goal_door.mp4"><img src="docs/media/goal_door.webp" width="100%" alt="The rover driving down a corridor to the doors at the end"></a>
      <br><b>"door", down the corridor</b>
    </td>
  </tr>
  <tr>
    <td align="center">
      <a href="docs/media/explore_the_room.mp4"><img src="docs/media/explore_the_room.webp" width="100%" alt="The rover exploring the lab and building the map"></a>
      <br><b>"explore the room"</b>
    </td>
    <td></td>
  </tr>
</table>

Not every command in those sessions reached a target. "go to the fridge", in a
lab with no fridge, was stopped from the terminal.

---

## Hardware

| Part | What it is | Why it's there |
|---|---|---|
| Lynxmotion A4WD3 chassis | 4 mecanum wheels, 12 V motors, 51:1 gearboxes | Mecanum wheels let it strafe sideways and rotate in place |
| 2× RoboClaw controllers | Motor drivers, one per side, USB serial | Run the motors and read the wheel encoders |
| Hokuyo UST-10LX | 2D laser scanner, Ethernet | Measures distance to walls in a flat slice. The main mapping sensor |
| Stereolabs ZED 2i | Stereo depth camera + IMU, USB 3 | Depth images and visual-inertial odometry |
| NVIDIA Jetson AGX Orin | Onboard computer, GPU | Runs everything |
| 3S LiPo, 11.1 V | Battery | Powers motors and electronics |
| 8BitDo SN30 Pro | Bluetooth gamepad | Manual driving |

### What is a mecanum wheel?

Each wheel has angled rollers around its rim. Because the rollers are free to
spin sideways, driving the four wheels at *different* speeds produces sideways
(strafing) motion, not just forward/back and turning. That makes the rover
**holonomic**: it can move in any direction without turning first.

The cost is that mecanum wheels slip more than normal ones, so wheel-based
position estimates drift faster, which is exactly why the camera and laser are
here.

---

## How the software fits together

The software is one loop: **sense → estimate → decide → act**, and the wheels
moving feeds straight back into the sensors.

```
 SENSE                 ESTIMATE                   DECIDE                ACT
 ─────                 ────────                   ──────                ───

 RoboClaw ──counts──► wheel_odometry ───┐
 encoders             (mecanum math)    │
                                        ├─► EKF ─► /odometry/filtered ──┐
 ZED 2i ──► zed_wrapper ─► custom_ ─────┘   (odom → base_link)          │
   │        (VIO)          covariance                                   │
   │                                                                    ▼
   └── point cloud ──────────────────────────────────────────►  Nav2 costmaps
                                                                        │
 Hokuyo ─► urg_node2 ─► /scan ─┬────────────────────────────►           │
                               ▼                                        │
                  slam_toolbox │ RTAB-Map │ AMCL ── /map ──────────►    │
                  (map → odom, exactly one at a time)                   ▼
 typed goal ─► cosmos_bridge (Cosmos3-Edge) ─┐                    Nav2 planner
 goal pose (RViz) ───────────────────────────┴─► rl_supervisor ─► + controller
                       (RL policy first; Nav2 if it fails)        (Smac + MPPI)
                                                                        ▼
                           /cmd_vel_smoothed (10), _rl (30) ──► autonomy_mux
                                                                        │ /cmd_vel_mux
                                                                        ▼
                                 /scan + ZED cloud + people ──► collision_monitor
                                                                        │ /cmd_vel_safe (prio 10)
                                                                        ▼
 gamepad ─► joy ─┬─► teleop_joy ─► /cmd_vel_joy    (prio 100) ──► twist_mux
                 └─► estop_node ─┬► /cmd_vel_estop (prio 250) ──►       │
                                 └► /cmd_vel_lock  (lock, 200) ─►       │ /cmd_vel
                                                                        ▼
                                                               roboclaw_driver
                                                                        │
                                                                     motors ⟲
```

Reading it layer by layer:

| Layer | What runs | Package |
|---|---|---|
| **Sense** | RoboClaw encoder reads, the ZED 2i (depth, RGB, visual-inertial odometry), the Hokuyo laser | `low_level_control_pkg`, `perception_pkg` |
| **Estimate: motion** | Wheel odometry and ZED odometry fused by an EKF into one smooth `odom → base_link` | `wheel_odometry`, `custom_covariance`, `sensor_fusion` |
| **Estimate: place** | Build a map (slam_toolbox in 2D, RTAB-Map in 3D) **or** localize in a saved one (AMCL). Each publishes `map → odom` | `mapping_localization_pkg` |
| **Decide** | Nav2 plans a route on the map and an MPPI controller follows it, dodging what the laser and camera see. Cosmos3-Edge can name where to go from a sentence, a spoken command or a photo, and `rl_supervisor` sends that goal to the RL policy, or to Nav2 when the policy fails | `navigation_pkg`, `rl_pkg`, `cosmos_pkg` |
| **Act** | `twist_mux` picks one velocity command by priority; the RoboClaw driver turns it into wheel speeds | `low_level_control_pkg` |

Four ideas make the rest of the repo readable:

**1. Odometry means "how far have I moved since I started?"** Three separate
things answer that question here: the wheels, the camera, and the fused
estimate. Each is imperfect in a different way: wheels slip, the camera loses
tracking in featureless corridors. Fusing them gives a better answer than any
one alone. That fusion is an **EKF** (Extended Kalman Filter), and its output is
`/odometry/filtered`.

**2. Odometry always drifts; a map fixes it.** Odometry is smooth but slowly
wrong, because errors accumulate forever. A map is the opposite: it can jump when the
robot recognises a place it has been before ("loop closure"), but it does not
drift. ROS keeps both by using two reference frames:

- `odom`: smooth, continuous, drifts. Safe for short-term control.
- `map`: corrected against the world, occasionally jumps. Correct long-term.

**3. Exactly one node may publish each coordinate transform.** This is the rule
that breaks a robot most often when violated, because two nodes publishing the
same transform makes the robot's position flicker between two answers, and
nothing errors out, it just behaves strangely.

| Transform | Meaning | Published by |
|---|---|---|
| `map → odom` | The drift correction | Exactly one of slam_toolbox, RTAB-Map or AMCL |
| `odom → base_link` | Where the robot is | The EKF, and **only** the EKF |
| `base_link → sensors, wheels` | Where parts are bolted on | `robot_state_publisher`, from the URDF model |

`base_link` is the robot's own reference point (centre of the chassis). This
layering is a ROS convention called REP-105, and the point of following it is that
any standard ROS navigation tool will work with this robot unmodified.

Because of rule 3, the wheel odometry node and the ZED wrapper both run with
their TF publishing **turned off**. They still publish their measurements as
topics, which the EKF consumes. They just are not allowed to state where the
robot is. Nav2 publishes no transforms either: it only reads the tree.

**4. There is exactly one way into the motors.** The RoboClaw driver listens to
`/cmd_vel` and nothing else, and only `twist_mux` publishes it. Everything that wants the rover to move publishes on
its own topic, and the mux forwards the highest-priority one that is still
talking:

| Source | Topic | Priority | Meaning |
|---|---|---|---|
| E-stop | `/cmd_vel_estop` | 250 | Zeros, sent the instant the stop button is pressed |
| E-stop lock | `/cmd_vel_lock` | 200 | While engaged, blocks everything below it |
| Joystick | `/cmd_vel_joy` | 100 | Holding the deadman overrides autonomy |
| RL policy | `/cmd_vel_rl` | 30 | Above Nav2, which is its fallback |
| Nav2 | `/cmd_vel_smoothed` | 10 | Autonomy, whenever no human is driving |

Autonomous commands pass the **collision monitor** first. It slows any that
would bring the footprint within 1.2 s of an obstacle seen by the laser or the
ZED cloud, or would enter a detected person's keep-out disk, and never limits
moving away. It stops autonomy if a sensor or person detection goes silent, so
**no autonomy without terminal 2 running**. The joystick is **not** checked, so
the operator can always drive out of a tight spot.

The lock is a heartbeat: `estop_node` keeps saying "clear" at 20 Hz, and if it
stops, the mux engages the lock on its own. So if `estop_node` is not running,
**nothing drives the rover**. That is deliberate, but it looks like "the rover
ignores me" if you forget it.

---

## Repo map

```
helios_ws/
├── src/
│   ├── helios_description/        The robot's physical model (URDF): sizes,
│   │                              where each sensor is bolted on
│   ├── low_level_control_pkg/     Motors, joystick, e-stop, the muxes and the
│   │                              collision monitor
│   ├── perception_pkg/            Sensors and fusion  ← a folder, NOT a package
│   │   ├── sensor_fusion/           the EKF + the bring-up launch file
│   │   ├── wheel_odometry/          encoder counts → position estimate
│   │   ├── camera/zed-ros2-wrapper/ ZED driver   (upstream submodule)
│   │   ├── camera/custom_covariance/ ours: adds the twist covariance the
│   │   │                            ZED driver never sets, for the EKF
│   │   ├── camera/zed_custom_tuning/ ours: our departures from Stereolabs'
│   │   │                            shipped parameter defaults
│   │   ├── camera/person_obstacles/ ours: ZED-detected people as obstacles
│   │   ├── lidar/urg_node2/         Hokuyo driver (upstream submodule)
│   │   └── lidar/custom_config/     ours: the Hokuyo's parameters and launch
│   │                                file, kept out of the submodule
│   ├── mapping_localization_pkg/  Map building and localization
│   │   ├── slam_toolbox/            2D laser SLAM
│   │   ├── rtabmap/                 3D camera + laser SLAM
│   │   ├── localization/            AMCL in an already-built map, self-recovery
│   │   └── exploration/             frontier detection and goal selection
│   ├── navigation_pkg/            Nav2: goal in, /cmd_vel_smoothed out. Config and
│   │                              launch only; every node is upstream nav2.
│   ├── rl_pkg/                    RL controller  ← a folder, NOT a package
│   │   ├── rl_sim/                  training simulator and exported policies
│   │   ├── rl_bridge/               the ROS node that drives with the policy
│   │   └── rl_supervisor/           goal routing: RL first, Nav2 on failure, else stop
│   ├── cosmos_pkg/                Goal reasoning  ← a folder, NOT a package
│   │   ├── cosmos/                  NVIDIA Cosmos docs and cookbooks  (upstream submodule)
│   │   ├── cosmos_server/           ours: Cosmos3-Edge in vLLM, in Docker, outside ROS
│   │   ├── cosmos_bridge/           ours: the ROS adapter, text or photo target in -> map goal out
│   │   ├── voice_server/            ours: Whisper speech-to-text over HTTP, outside ROS
│   │   └── voice_bridge/            ours: push-to-talk, microphone in -> text target out
│   └── sim_pkg/                   Gazebo simulation of the rover, for testing
│                                  the whole stack without the hardware
├── models/                        Model weights, gitignored
├── datasets/                      Recorded runs, gitignored
├── .venvs/                        Python virtualenvs, gitignored
├── build/  install/  log/         Generated by the build, not in git
└── README.md                      This file
```

Two things to know about this layout:

**`perception_pkg`, `rl_pkg` and `cosmos_pkg` are plain directories, not ROS
packages.** They group related packages. The real package names, the ones you
pass to `ros2 launch` and `colcon build --packages-select`, are
`sensor_fusion`, `wheel_odometry`, `custom_covariance`, `person_obstacles`,
`zed_custom_tuning`, `custom_config`, `rl_bridge`, `rl_supervisor`,
`cosmos_bridge` and `voice_bridge`. Every other top-level folder under `src/` *is* a package.

`cosmos_server` and `voice_server` are our code but not ROS packages, and colcon
never builds them. The reasoner runs in Docker and the speech server in its own
virtualenv, so neither shares an interpreter with ROS 2 Jazzy. `rl_sim` is the
same: it trains in `.venvs/rl_train`, outside colcon.

**The three vendor folders are git submodules** pulled from Stereolabs, Hokuyo
and NVIDIA. Do not edit them: changes there are not tracked by
this repo and will be lost.
Clone with `git clone --recurse-submodules`, or run `git submodule update
--init --recursive` if you already cloned.

That is exactly why each sensor folder holds the vendor submodule **plus** our
own package or packages beside it: `custom_covariance` and `zed_custom_tuning`
for the camera, `custom_config` for the laser. Everything for a sensor is in
that sensor's folder; what stays in `sensor_fusion` is the fusion layer itself.

The two vendors differ in how much we had to own. The ZED wrapper accepts a
parameter override file, so `zed_custom_tuning` is a YAML and nothing more.
`urg_node2` hardcodes its parameter path with no override, so `custom_config`
had to take over the launch file as well.

---

## First-time setup

Assumes Ubuntu 24.04 with ROS 2 Jazzy and JetPack already installed.

```bash
# 1. Get the code, including the driver submodules
git clone --recurse-submodules <repo-url> ~/helios_ws

# 2. Dependencies, read from each package's package.xml
cd ~/helios_ws
rosdep install --from-paths src --ignore-src -r -y

# 3. Build
cd ~/helios_ws
colcon build --symlink-install
source install/setup.bash
```

Then three hardware steps, each covered in the package README that owns it:

1. **ZED SDK** must be installed separately from Stereolabs, matching your
   JetPack version → [`perception_pkg`](src/perception_pkg/README.md)
2. **Laser scanner network**. It lives at `192.168.0.10`, so the Jetson's wired
   interface must be on that subnet. Check with `ping 192.168.0.10` →
   [`perception_pkg`](src/perception_pkg/README.md)
3. **Motor controller serial ports**. A udev rule pins them to stable names ->
   [`low_level_control_pkg`](src/low_level_control_pkg/README.md)

> **Every new terminal needs `source ~/helios_ws/install/setup.bash`** before
> any `ros2` command will find this workspace. This catches everyone at least
> once: the symptom is `Package 'sensor_fusion' not found`.

---

## Running it

Four terminals to map, a fifth to navigate. Only the first has a hard ordering
requirement: it owns the RoboClaw serial ports, and two processes on one port
corrupt each other's packets.

```bash
source ~/helios_ws/install/setup.bash        # in EVERY terminal

ros2 launch low_level_control_pkg roboclaw_driver.launch.py   # 1. motors
ros2 launch sensor_fusion bringup.launch.py                   # 2. sensors + EKF
ros2 launch low_level_control_pkg joy_teleop.launch.py        # 3. joystick
ros2 launch mapping_localization_pkg slam_toolbox.launch.py   # 4. a mapper
ros2 launch navigation_pkg navigation.launch.py               # 5. autonomy (optional)
```

**Hold the right shoulder button (R) to drive.** Release it and the rover
stops. **Keep the rover still for the first ~5 seconds** after terminal 2
starts, while the ZED aligns against gravity.

Exactly one terminal-4 mapper at a time: all three publish `map -> odom`.
Terminals 3 and 5 can run together: `twist_mux` gives the joystick priority
over Nav2, so holding the deadman overrides autonomy and releasing it hands
control back.

No rover to hand? [`sim_pkg`](src/sim_pkg/README.md) runs the same stack in
Gazebo; see the simulation section of the runbook.

> **[launch_helios.md](launch_helios.md) is the full runbook.** Pre-flight
> checks, every launch argument, what to verify at each stage, how to save a
> run, shutdown order, and what to do when something does not come up.

---

## Vocabulary

Terms used throughout this repo and the ROS documentation:

- **TF / transform**: the relationship between two coordinate frames ("the
  laser sits 20 cm forward of the chassis centre"). ROS maintains a tree of
  these so any sensor reading can be expressed relative to any other part.
- **Frame**: a named coordinate system. `base_link`, `odom`, `map`, `laser`.
- **Odometry**: an estimate of how far the robot has moved, from its own
  sensors.
- **VIO** (visual-inertial odometry): odometry from a camera plus an IMU. What
  the ZED produces.
- **IMU**: accelerometer + gyroscope. Measures rotation and acceleration.
- **EKF** (Extended Kalman Filter): the algorithm that merges several noisy
  estimates into one better estimate.
- **SLAM**: Simultaneous Localisation and Mapping: building a map while
  simultaneously working out where you are in it.
- **Loop closure**: recognising a previously visited place, which lets SLAM
  correct accumulated drift.
- **Occupancy grid**: a 2D map as a grid of cells: free, occupied, or unknown.
  What `/map` contains and what you see in RViz.
- **Node**: one running ROS program. **Topic**: a named stream of messages
  between nodes. **Launch file**: a script that starts several nodes together
  with their settings.
- **Lifecycle node**: a node that must be explicitly configured and activated
  before it does anything. The laser driver and slam_toolbox are both of these;
  the launch files handle the transitions.
- **URDF**: the XML format describing the robot's physical structure.
- **RViz**: the 3D viewer for ROS data.
- **QPPS**: quadrature pulses per second, the RoboClaw's speed unit.
- **REP-105**: the ROS convention defining the `map`/`odom`/`base_link`
  frame layering described above.

---

## Where to read next

To run the rover, go straight to
**[launch_helios.md](launch_helios.md)**, the end-to-end runbook.

To understand it, in this order:

1. [`helios_description`](src/helios_description/README.md): the robot's
   physical model and the full transform tree
2. [`perception_pkg`](src/perception_pkg/README.md): sensor hardware setup
   - [`sensor_fusion`](src/perception_pkg/sensor_fusion/README.md): the EKF and
     transform ownership in detail
   - [`wheel_odometry`](src/perception_pkg/wheel_odometry/README.md): mecanum
     kinematics and calibration
3. [`low_level_control_pkg`](src/low_level_control_pkg/README.md): motor
   control, teleop, and the safety mechanisms
4. [`mapping_localization_pkg`](src/mapping_localization_pkg/README.md): both
   mapping approaches, localizing in a saved map, and how maps are saved
5. [`navigation_pkg`](src/navigation_pkg/README.md): Nav2, and the
   mecanum-specific tuning that a differential-drive config would get wrong
6. [`rl_pkg`](src/rl_pkg/README.md): the RL policy, how it is trained in
   MuJoCo, and `rl_supervisor`'s fallback to Nav2
7. [`cosmos_pkg`](src/cosmos_pkg/README.md): Cosmos3-Edge goal reasoning from
   words, voice or a photo, and what it is and is not trusted with
8. [`sim_pkg`](src/sim_pkg/README.md): the Gazebo simulation, what it models
   and what it does not
