# helios_description

The robot's physical model: how big Helios is, and where every wheel and sensor
sits relative to the chassis.

Nothing here moves the robot or reads a sensor. It lets the rest of the stack
answer one question: *given a laser reading 2 m ahead of the scanner, where is
that point relative to the robot?*

**Read [the root README](../../README.md) first** for the system overview.

---

## What it does

Sensors report data in their own frames. To combine them, something must know
the fixed offsets between those frames and the robot's centre.

That is a **URDF**: **links** (rigid parts) joined by **joints**. It is written
as **xacro** (URDF plus variables, maths and macros), so the wheel radius is
defined once and the four wheels come from one macro.

```
 urdf/helios.urdf.xacro ──xacro──► robot_description ──► robot_state_publisher
                                                                │
                              joint_state_publisher ──/joint_states──┤
                                                                ▼
                                                  /tf_static, /tf (base_link -> parts)
                                                                │
              ┌─────────────────────┬───────────────────────────┼──────────────┐
              ▼                     ▼                           ▼              ▼
       EKF (ZED twist)    slam_toolbox / AMCL (laser)    Nav2, collision     RViz
                                                         monitor
```

| Upstream | Downstream |
|---|---|
| None. Geometry is hand-measured and lives in the xacro files | Every node that transforms between `base_link` and a sensor frame |

### Frame conventions

| Standard | What it fixes | This package's part |
|---|---|---|
| **REP-103** | x forward, y left, z up; metres and radians | Every link and joint |
| **REP-105** | `map -> odom -> base_link -> parts` | Only `base_link` and below |

`base_link` is the chassis geometric centre, at wheel-axle height.

---

## The frame tree

```
        odom                      (owned by the EKF in sensor_fusion)
          │
     base_link                    root here; chassis centre, axle height
          ├── base_link_inertia   mass/inertia holder, zero offset
          ├── base_footprint      ground projection, z = -0.076 m
          ├── front_left_wheel    ┐
          ├── front_right_wheel   │ continuous joints, rotate about y
          ├── rear_left_wheel     │
          ├── rear_right_wheel    ┘
          ├── zed_camera_link     ZED 2i mount point
          └── laser               Hokuyo UST-10LX optical centre
```

All joints are **fixed** except the four wheels, which are **continuous**.

| Frame | Why it exists |
|---|---|
| `base_footprint` | Ground projection, at z = 0. A *child* of `base_link`, so `base_link` keeps exactly one parent (`odom`) |
| `base_link_inertia` | KDL cannot hold mass on a root link, so the chassis mass lives on this zero-offset child |
| `laser` | Matches `urg_node2`'s `frame_id`, so `/scan` lands here |
| `zed_camera_link` | The root the ZED wrapper hangs its internal camera frames from |

---

## Where everything sits

Top view, wheel corners (x forward, y left):

```
        y
        ▲
 FL ●───┼───● FR          FL, RR use A4WD3-W-ME-B.STL
    │   │   │             FR, RL use A4WD3-W-ME-A.STL
    │   ⊗───┼──► x        ⊗ = base_link
    │       │
 RL ●───────● RR
       x = ±0.110 m,  y = ±0.165 m
```

| Frame | Joint | Type | Origin xyz (m) | rpy | Source |
|---|---|---|---|---|---|
| `base_link_inertia` | `base_link_inertia_joint` | fixed | 0, 0, 0 | 0 0 0 | KDL workaround |
| `base_footprint` | `base_footprint_joint` | fixed | 0, 0, -0.076 | 0 0 0 | `-wheel_radius` |
| `front_left_wheel` | `front_left_wheel_joint` | continuous | +0.110, +0.165, 0 | 0 0 0 | measured |
| `front_right_wheel` | `front_right_wheel_joint` | continuous | +0.110, -0.165, 0 | 0 0 0 | measured |
| `rear_left_wheel` | `rear_left_wheel_joint` | continuous | -0.110, +0.165, 0 | 0 0 0 | measured |
| `rear_right_wheel` | `rear_right_wheel_joint` | continuous | -0.110, -0.165, 0 | 0 0 0 | measured |
| `zed_camera_link` | `zed_mount_joint` | fixed | +0.106, 0, +0.070 | 0 0 0 | hand-measured |
| `laser` | `laser_mount_joint` | fixed | +0.050, 0, +0.120 | 0 0 0 | hand-measured |

Chassis collision box: 0.320 x 0.240 x 0.0785 m, centred on `base_link`.

---

## Files

| Path | What it holds |
|---|---|
| `urdf/helios.urdf.xacro` | Top level. Includes the other three, nothing else |
| `urdf/common.xacro` | Mesh scale and rotation, the three materials. Included first |
| `urdf/base.xacro` | Chassis, 4 mecanum wheels, drive geometry constants |
| `urdf/sensors.xacro` | ZED and laser mount frames |
| `launch/description.launch.py` | `robot_state_publisher`, a joint state publisher, optional RViz |
| `rviz/view.rviz` | RViz layout (Fixed Frame `base_footprint`, RobotModel, TF) |
| `meshes/*.STL` | CAD geometry for display |
| `CMakeLists.txt` | Installs `urdf/`, `launch/`, `rviz/`, `meshes/` |

### Xacro structure

`common.xacro` **must be included first**, because the other two consume its
properties and materials. It is included only once: a repeated `<material>`
makes `urdf_parser` fail with `material '<name>' is not unique`.

### Drive geometry (`urdf/base.xacro`)

| Property | Value | Meaning |
|---|---|---|
| `wheel_radius` | 0.076 m | 152 mm wheel diameter / 2 |
| `half_wheelbase` | 0.110 m | front-rear axle spacing / 2 |
| `half_track` | 0.165 m | left-right wheel spacing / 2 |

The same measurements appear in full (not halved) in two YAML files:

| File | Used for |
|---|---|
| `perception_pkg/wheel_odometry/config/wheel_odometry.yaml` | Encoder counts to distance and yaw |
| `low_level_control_pkg/config/roboclaw.yaml` | m/s to encoder counts/s |

**If you re-measure the rover, update all three.** The two YAMLs are checked
against each other by `low_level_control_pkg/test/test_shared_geometry.py`;
this xacro is not checked.

Mecanum wheels are *handed*: diagonal pairs have mirrored rollers, so there are
two wheel meshes (`A4WD3-W-ME-A/B.STL`) on diagonal corners. Visuals use the
STL meshes; collisions use simple boxes and cylinders.

### Sensor mounts (`urdf/sensors.xacro`)

> **Both offsets are hand-measured** from `base_link` to the point each driver
> anchors to: the laser's rotating mirror, and the ZED's bottom screw hole.
> Re-check after any remount. Nothing downstream corrects them.

| Joint | Who depends on it | Effect of an error |
|---|---|---|
| `laser_mount_joint` | slam_toolbox scan matching, AMCL, collision monitor | A translation error `d` becomes `(R(φ) - I)·d`, up to `2·d` at a 180° turn. A subtly skewed map |
| `zed_mount_joint` | EKF (rotates ZED VIO twist into `base_link`), ZED cloud | Wrong velocity and cloud placement |

The laser's `rpy` of zero means its 0° bearing points forward, with the cable
and the 90° dead zone facing aft. Remounting it cable-forward needs
`rpy="0 0 ${pi}"`.

This URDF owns `base_link -> zed_camera_link`. The ZED wrapper is launched with
`publish_tf:=false` in `sensor_fusion/launch/bringup.launch.py`, so the frame
never gets two parents.

### Meshes

STL exports in millimetres (scale `0.001`). `mesh_rpy` and the per-mesh offsets
map CAD axes into REP-103 and were derived from each STL's bounding box, so
they are for display only. `ZED2i.STL` has its own rotation on its `<visual>`.

---

## Build

```bash
cd ~/helios_ws
colcon build --packages-select helios_description --symlink-install
source install/setup.bash
```

The xacro is expanded at every launch, so with `--symlink-install` an edit takes
effect on the next launch without a rebuild.

## Run

On the rover you do not run this directly: `sensor_fusion`'s bringup includes
it with `gui:=false`. To inspect the model standalone:

```bash
ros2 launch helios_description description.launch.py
```

| Argument | Default | Effect |
|---|---|---|
| `gui` | `true` | `joint_state_publisher_gui` sliders for the wheels. `false` publishes zero angles (what the rover uses; nothing reads wheel angle) |
| `rviz` | `true` | Opens RViz with `rviz/view.rviz` |

---

## Verify

**1. The xacro parses.** Do this after every edit (source the workspace first,
since `$(find helios_description)` needs the ament index):

```bash
xacro src/helios_description/urdf/helios.urdf.xacro > /tmp/helios.urdf
check_urdf /tmp/helios.urdf
```

Expect `base_link` as root with 8 children.

**2. A mount offset is what you intended:**

```bash
ros2 run tf2_ros tf2_echo base_link laser
```

The translation must match `sensors.xacro` and the table above.

**3. It looks right in RViz.** Wheels at the corners, sensors on the top plate,
nothing rotated 90°. Dragging a slider should spin a wheel about its axle; a
wheel that orbits the robot has a wrong joint axis or origin.

**4. On the rover,** drive up to a flat wall: `/scan` should form a straight
line parallel to it at the right distance. A rotated or offset scan points at
`laser_mount_joint`.

---

## Related

- [`perception_pkg/sensor_fusion`](../perception_pkg/sensor_fusion/README.md):
  owns `odom -> base_link`, includes this package's launch file
- [`perception_pkg/wheel_odometry`](../perception_pkg/wheel_odometry/README.md):
  uses the same geometry constants
- [`low_level_control_pkg`](../low_level_control_pkg/README.md): converts
  velocity commands using the same geometry
