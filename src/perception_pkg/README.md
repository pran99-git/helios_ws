# perception_pkg

Everything sensing-related: read every sensor, turn raw readings into motion
and obstacles, and fuse the motion into one estimate. The layer ends at
`/odometry/filtered`, the `odom -> base_link` transform, `/scan`, and the
`/people/*` clouds.

> **`perception_pkg` is a directory, not a ROS package.** It has no
> `package.xml`. It holds six ROS packages of ours and two vendor drivers as git
> submodules. `colcon` finds the nested packages automatically.

**Read [the root README](../../README.md) first** for the system overview.

---

## What's in here

```
perception_pkg/
├── sensor_fusion/           OURS  EKF + whole-layer bring-up + camera/laser RViz layout
├── wheel_odometry/          OURS  encoder counts -> /wheel/odometry
├── camera/
│   ├── zed-ros2-wrapper/    submodule, Stereolabs ZED 2i driver (v5.4.0)
│   ├── zed_custom_tuning/   OURS  our ZED parameter overrides
│   ├── custom_covariance/   OURS  gives the ZED odometry a real twist covariance
│   └── person_obstacles/    OURS  ZED person detections -> obstacle clouds
└── lidar/
    ├── urg_node2/           submodule, Hokuyo driver (ver1.0.0-3)
    └── custom_config/       OURS  Hokuyo parameters, launch file, laser RViz layout
```

Each sensor folder has the same boundary: the submodule is vendor content that
`git submodule update` reverts, and the packages beside it are ours and safe to
edit. `sensor_fusion` keeps only what spans sensors.

| Package | Read this |
|---|---|
| `sensor_fusion` | [README](sensor_fusion/README.md): the EKF, transform ownership, bring-up |
| `wheel_odometry` | [README](wheel_odometry/README.md): mecanum kinematics, calibration |
| `zed_custom_tuning` | [README](camera/zed_custom_tuning/README.md): ZED overrides and which parameters cannot be overridden |
| `custom_covariance` | [README](camera/custom_covariance/README.md): why the EKF fuses `/zed/odom_with_cov` |
| `person_obstacles` | [README](camera/person_obstacles/README.md): people as costmap obstacles and a collision monitor keep-out |
| `custom_config` | [README](lidar/custom_config/README.md): why the Hokuyo launch lives outside the submodule |
| ZED wrapper | Upstream [README](camera/zed-ros2-wrapper/README.md) |
| Hokuyo driver | Upstream [README](lidar/urg_node2/README.md) |

---

## How the pieces connect

```
 low_level_control_pkg          zed_wrapper (ZED 2i)                      urg_node2 (Hokuyo)
 roboclaw/wheel_encoders        │                    │                         │
        │                       │ /zed/zed_node/odom │ obj_det/objects         │
        ▼                       ▼                    ▼                         │
 wheel_odometry_node    zed_odom_covariance    person_obstacles               │
        │ /wheel/odometry       │ /zed/odom_with_cov │ /people/*               │ /scan
        ▼                       ▼                    ▼                         ▼
 ┌──────────────────────────────────┐     costmaps, collision monitor   SLAM, AMCL, costmaps,
 │ ekf_filter_node (sensor_fusion)  │                                   collision monitor, rl_pkg
 └────────────────┬─────────────────┘
                  │ /odometry/filtered + TF odom -> base_link
                  ▼
   mapping_localization_pkg, navigation_pkg, rl_pkg
```

| Output | Producer | Main consumers |
|---|---|---|
| `/odometry/filtered`, TF `odom -> base_link` | `sensor_fusion` | `mapping_localization_pkg`, `navigation_pkg`, `rl_pkg` |
| `/scan` | `urg_node2` via `custom_config` | slam_toolbox, AMCL, costmaps, collision monitor, `rl_pkg` |
| `/people/personal_space`, `/people/clearing` | `person_obstacles` | Nav2 `people_layer` |
| `/people/keep_out` | `person_obstacles` | `collision_monitor` |
| `/zed/zed_node/point_cloud/cloud_registered` | ZED wrapper | local costmap |
| RGB-D, IMU | ZED wrapper | RTAB-Map |

Only velocities are fused, and the IMU is not a separate EKF input (the ZED
odometry already contains it). The [`sensor_fusion` README](sensor_fusion/README.md)
explains both.

---

## Hardware setup

### Hokuyo UST-10LX (Ethernet)

The scanner is at `192.168.0.10`, port `10940`. The Jetson's wired interface
is **`end0`** and must be on `192.168.0.0/24`.

```bash
nmcli con up lidar-ethernet                  # profile on this machine
ping 192.168.0.10                            # must reply before launching
ip -brief link show end0                     # NO-CARRIER = cable or power
```

Settings live in
[`lidar/custom_config/config/urg_node2.yaml`](lidar/custom_config/config/urg_node2.yaml),
not in the submodule. `frame_id: laser` must match the `laser` link in
`helios_description/urdf/sensors.xacro`.

### ZED 2i (USB 3)

1. Install the ZED SDK matching this JetPack/CUDA. The wrapper needs it to
   build and run.
2. Plug into a USB 3.0 port. USB 2.0 enumerates but cannot carry the data.
3. Check with `ZED_Explorer` or `ZED_Diagnostic`.

The first launch optimises the depth and detection models for this GPU. That
takes several minutes, once; the camera looks frozen meanwhile.

Vendor defaults are in `camera/zed-ros2-wrapper/zed_wrapper/config/`. Read
them, do not edit them. Our changes go in
[`camera/zed_custom_tuning/config/zed_overrides.yaml`](camera/zed_custom_tuning/config/zed_overrides.yaml).
`depth_mode` stays at the vendor's `NEURAL_LIGHT`, the largest CPU/GPU consumer
on the robot.

### Submodules

```bash
git submodule update --init --recursive
```

Keep them clean: local patches are invisible to this repo and get reverted.

---

## Build

```bash
cd ~/helios_ws
colcon build --symlink-install            # whole workspace, drivers included
source install/setup.bash
```

This layer only:

```bash
colcon build --symlink-install --packages-select wheel_odometry sensor_fusion \
    custom_covariance person_obstacles zed_custom_tuning custom_config
```

---

## Run

```bash
ros2 launch sensor_fusion bringup.launch.py      # whole layer: description, drivers, nodes, EKF
```

Arguments (`camera`, `lidar`, `rviz`) are in the
[`sensor_fusion` README](sensor_fusion/README.md). The end-to-end order with
the other layers is in [`launch_helios.md`](../../launch_helios.md).

One sensor alone, to find which half is broken:

```bash
ros2 launch custom_config lidar.launch.py                          # laser only
ros2 launch zed_wrapper zed_camera.launch.py camera_model:=zed2i \
    ros_params_override_path:=$(ros2 pkg prefix --share zed_custom_tuning)/config/zed_overrides.yaml
```

Use `custom_config`'s `lidar.launch.py`, never `urg_node2 urg_node2.launch.py`:
the upstream one reads the submodule's own parameter file.

---

## Verify

```bash
ros2 topic hz /scan                                # ~40 Hz
ros2 topic hz /zed/zed_node/rgb/color/rect/image   # ~30 Hz
ros2 topic hz /zed/odom_with_cov                   # ~30 Hz, what the EKF fuses
ros2 topic hz /people/keep_out                     # matches the detector rate
ros2 topic hz /odometry/filtered                   # ~30 Hz
```

| Layout | Command | Expect |
|---|---|---|
| Laser alone | `rviz2 -d $(ros2 pkg prefix --share custom_config)/rviz/lidar_scan.rviz` | Scan traces the room |
| Camera + laser | `rviz2 -d $(ros2 pkg prefix --share sensor_fusion)/rviz/visual_odometry_with_lidar.rviz` | Scan and cloud overlap on the same surfaces |

A wall appearing twice, offset from itself, means the mount offsets in
`helios_description/urdf/sensors.xacro` are wrong.

---

## Common problems

| Symptom | Cause | Fix |
|---|---|---|
| `could not open ethernet port` | Scanner port not ready, or wrong subnet | `ping 192.168.0.10`, wait, relaunch |
| Camera launches then exits | ZED SDK missing or mismatched | Reinstall the matching SDK |
| Camera stalls minutes on first run | SDK optimising models | One-off; wait |
| `Gravity alignment issues detected` | Rover moved during ZED startup | Keep still ~5 s, relaunch |
| Autonomy will not move, joystick works | No `/people/keep_out` (camera off or detection down) | Bring the camera up; the collision monitor stops autonomy by design |
| Scan and cloud do not overlap | URDF mount offsets | Measure and update `sensors.xacro` |

---

## Related

- [`helios_description`](../helios_description/README.md): sensor mounts
- [`low_level_control_pkg`](../low_level_control_pkg/README.md): encoder counts, collision monitor
- [`mapping_localization_pkg`](../mapping_localization_pkg/README.md) and [`navigation_pkg`](../navigation_pkg/README.md): consumers
