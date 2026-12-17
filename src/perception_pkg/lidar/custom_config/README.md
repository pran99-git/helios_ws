# custom_config

Our parameters, launch file and RViz layout for the Hokuyo UST-10LX laser
scanner, kept outside the vendor submodule.

`urg_node2` is a git submodule pinned to an upstream commit. Anything edited
inside it is reverted by `git submodule update`. This package sits beside it
in `lidar/` and owns everything we configure, so the submodule is used purely
as a driver binary.

```
config/urg_node2.yaml    driver parameters: IP, port, frame_id, angle limits
launch/lidar.launch.py   replaces the submodule's launch file
rviz/lidar_scan.rviz     layout for checking the laser on its own
```

---

## Architecture

```
  custom_config (ours)                        urg_node2 (submodule)
  ────────────────────                        ─────────────────────
  launch/lidar.launch.py ──── starts ────►   urg_node2_node (LifecycleNode)
  config/urg_node2.yaml  ──── params ────►          │
                                                    │ configure, then activate
        Hokuyo UST-10LX ── Ethernet 192.168.0.10 ───┤
                                                    ▼
                                                  /scan  (frame: laser)
                                                    │
                ┌──────────────────┬────────────────┼──────────────────┐
                ▼                  ▼                ▼                  ▼
          slam_toolbox / AMCL   Nav2 costmaps   collision_monitor   rl_bridge
```

| Direction | Package | Relation |
|---|---|---|
| Upstream | `urg_node2` (submodule) | Supplies the driver executable only |
| Caller | [`sensor_fusion`](../../sensor_fusion/README.md) | `bringup.launch.py` includes `lidar.launch.py` when `lidar:=true` |
| Geometry | [`helios_description`](../../../helios_description/README.md) | `laser` link and `laser_mount_joint` in `urdf/sensors.xacro` |
| Downstream | mapping, navigation, collision monitor, RL | All read `/scan` |

### Why we own the launch file

Upstream's `urg_node2.launch.py` hardcodes its parameter file path with no
argument to override it. `lidar.launch.py` declares the same lifecycle node
against `config/urg_node2.yaml` here instead. The node does not auto-activate,
so the launch file drives `configure -> activate` through event handlers.

### Why the params file is keyed `/**:`

Launch arguments leak between sibling includes. In `bringup.launch.py` the ZED
include sets `node_name` to `zed_node` first, and a `DeclareLaunchArgument`
default only fills a value that is not already set. A node-name-keyed file
would then silently apply nothing, leaving the driver on the wrong IP and
`frame_id`. `/**` applies whatever the node is called, and `bringup.launch.py`
also passes `node_name:=urg_node2` explicitly.

---

## Configuration

| Parameter | Value | Unit | Meaning |
|---|---|---|---|
| `ip_address` | `192.168.0.10` | | Scanner's factory address |
| `ip_port` | `10940` | | SCIP/TCP port, fixed in firmware |
| `frame_id` | `laser` | | Must match the `laser` link in `sensors.xacro` |
| `calibrate_time`, `synchronize_time` | `false` | | Scans are stamped with ROS time on arrival |
| `publish_intensity`, `publish_multiecho` | `false` | | Nothing downstream reads them |
| `angle_min`, `angle_max` | `-3.14`, `3.14` | rad | Wider than the ~270 deg FOV: no crop |
| `skip`, `cluster` | `0`, `1` | | Every scan, full resolution |

Launch arguments:

| Argument | Default | Meaning |
|---|---|---|
| `config_file` | `config/urg_node2.yaml` | Parameter file |
| `node_name` | `urg_node2` | Driver node name |
| `scan_topic` | `scan` | Topic the `LaserScan` is published on |
| `auto_start` | `true` | Drive the lifecycle node to active automatically |

---

## Network setup

The scanner talks over **Ethernet**, not USB. The Jetson's wired interface is
**`end0`** and must be on `192.168.0.0/24`:

```bash
nmcli con up lidar-ethernet     # the profile on this machine
ping -c 3 192.168.0.10          # must reply before you launch anything
```

`ip -brief link show end0` showing `NO-CARRIER` means the cable is unplugged
or the scanner is unpowered. `could not open ethernet port` at launch usually
means the scanner's TCP port was not ready yet; wait a few seconds and
relaunch.

---

## Build and run

```bash
cd ~/helios_ws
colcon build --packages-select custom_config --symlink-install
source install/setup.bash
```

`ros2 launch sensor_fusion bringup.launch.py` includes it. The laser on its
own:

```bash
ros2 launch custom_config lidar.launch.py
ros2 launch custom_config lidar.launch.py scan_topic:=/scan_raw
```

Use this, **not** `ros2 launch urg_node2 urg_node2.launch.py`, which reads the
submodule's parameters.

Verify:

```bash
ros2 topic hz /scan                              # ~40 Hz
ros2 lifecycle get /urg_node2                    # active [3]
rviz2 -d $(ros2 pkg prefix --share custom_config)/rviz/lidar_scan.rviz   # Fixed Frame: laser
```

A scan rotated relative to the room points at `laser_mount_joint` in
`sensors.xacro`. That joint is hand-measured and is slam_toolbox's
scan-matching lever arm; re-check it after any remount. Its `rpy="0 0 0"`
assumes the cable and dead zone face aft.
