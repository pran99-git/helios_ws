# low_level_control_pkg

Everything that touches the motors. This package owns the two RoboClaw motor
controllers: it drives the wheels, reads the encoders, and publishes those
readings for the rest of the stack.

It also holds the last stages of the velocity path: the two priority muxes,
the collision monitor that checks autonomous commands, the latching e-stop and
joystick teleop.

**Read [the root README](../../README.md) first** for the system overview.

---

## Where it sits

```
 rl_bridge (RL policy)             Nav2 velocity_smoother
   /cmd_vel_rl, priority 30          /cmd_vel_smoothed, priority 10
            └──────────────┬──────────────┘
                           ▼
                     autonomy_mux
                           │ /cmd_vel_mux
                           ▼
                   collision_monitor ◄── /scan, ZED cloud, /costmap_obstacles, /people/keep_out
                           │ /cmd_vel_safe, priority 10
     gamepad /joy          │
      │        │           │
      ▼        ▼           │
 teleop_joy  estop_node    │
      │        │ /cmd_vel_estop (zeros), priority 250
      │        │ /cmd_vel_lock (heartbeat), lock 200
      │ /cmd_vel_joy, priority 100
      └────────┴───────────┘
               ▼
           twist_mux  ◄── sole publisher of /cmd_vel
               │ /cmd_vel
               ▼
      roboclaw_driver_node  ◄── sole owner of both serial ports
          │            │
   speed commands   roboclaw/wheel_encoders
          ▼            ▼
      RoboClaws     wheel_odometry_node (perception_pkg)
```

| Direction | Topic | Peer |
|---|---|---|
| In | `/cmd_vel_rl` | `rl_bridge` ([`rl_pkg`](../rl_pkg)) |
| In | `/cmd_vel_smoothed` | Nav2's velocity smoother ([`navigation_pkg`](../navigation_pkg)) |
| In | `/scan`, `/zed/zed_node/point_cloud/cloud_registered`, `/people/keep_out` | Collision monitor sources ([`perception_pkg`](../perception_pkg)) |
| In | `/local_costmap/costmap` | Remembered obstacles, republished as `/costmap_obstacles` ([`navigation_pkg`](../navigation_pkg)) |
| In | `/joy` | `joy_node` (gamepad) |
| In | `/estop/request` (`std_msgs/Bool`) | Any publisher; engage only |
| Out | `roboclaw/wheel_encoders` (`sensor_msgs/JointState`, raw counts, 30 Hz) | [`wheel_odometry`](../perception_pkg/wheel_odometry/README.md) |
| Out | `/estop/engaged` (`std_msgs/Bool`) | Operator, logging |

---

## The one architectural rule

**`roboclaw_driver_node` is the only process that ever opens the RoboClaw serial
ports.** Everything else talks to it over ROS topics.

RoboClaw's packet-serial protocol is half-duplex on one UART. Two processes on
one port interleave their bytes and corrupt each other's packets, and a
corrupted packet sent to a motor controller is a safety problem.

- `wheel_odometry_node` reads `roboclaw/wheel_encoders`, never a port.
- Teleop publishes `/cmd_vel_joy` into `twist_mux`, never a port.
- The two calibration scripts (`wheel_monitor`, `calibrate_qpps`) open the
  ports directly, so **stop the driver first**. They print that hint if the
  port will not open.

**Run the driver exactly once.** `teleop.launch.py` bundles its own copy of
`roboclaw_driver.launch.py`, so never start both.

---

## Closed-loop control

The driver uses the RoboClaw's **Speed/QPPS** command, not raw duty cycle:

| Command | Meaning | Wheel loses traction |
|---|---|---|
| Duty cycle | "apply 40 % power", open loop | Spins up freely |
| Speed | "turn at 3000 counts/s", controller's own PID | PID throttles it back |

**QPPS** (quadrature pulses per second) is the top-speed reference the PID
scales against. Both controllers on this rover report **7590 QPPS, about
1.48 m/s** at the wheel.

So `/cmd_vel` carries **true SI units** (m/s, rad/s), not a normalised
`[-1, 1]` range. Commands are acceleration-ramped (`drive_accel`), and the same
ramp is the deceleration for every stop.

Mecanum inverse kinematics, with `rot = L * wz` and
`L = (wheelbase + track_width) / 2`:

```
fl = x - y - rot        fr = x + y + rot
rl = x + y - rot        rr = x - y + rot
```

This is the exact inverse of the forward kinematics in `wheel_odometry_node`,
so a wheel that reads positive when driven forward is also commanded positive.
If any wheel would exceed the QPPS ceiling, all four are scaled down together,
which keeps the commanded direction.

---

## Files

```
roboclaw/                     Talks to or models the controllers
  roboclaw_driver_node.py     The ROS node. Owns both serial ports
  roboclaw_driver.py          Packet-serial protocol, CRC16. No ROS
  mecanum_kinematics.py       Body twist -> per-wheel counts/s. No ROS
teleop/                       Generates commands, never touches serial
  teleop_joy_node.py          /joy -> /cmd_vel_joy, deadman gated
  speed_limits.py             Resolves the QPPS ceiling. No ROS
estop/                        Latching emergency stop
  estop_node.py               Gamepad or /estop/request -> zeros + lock
  estop_state.py              The latch itself. No ROS
costmap_obstacles/            Local costmap memory as a monitor source
  costmap_obstacles_node.py   /local_costmap/costmap -> /costmap_obstacles cloud
  grid_points.py              Lethal cells near the rover. No ROS
calibration/                  Bench tools, talk to the hardware directly
  calibrate_qpps.py           Measures each motor's top speed (QPPS)
  wheel_monitor.py            Live per-corner encoder table, read only
launch/
  roboclaw_driver.launch.py   Driver, both muxes, collision monitor, costmap_obstacles, e-stop
  joy_teleop.launch.py        joy_node + teleop_joy
  teleop.launch.py            Both of the above, for bench tests
config/
  roboclaw.yaml               Driver: ports, geometry, limits, ramp
  teleop.yaml                 Joystick axes, deadman, speeds
  estop.yaml                  E-stop buttons and topics
  twist_mux.yaml              autonomy_mux and twist_mux priorities
  collision_monitor.yaml      Footprint, timing and sensor sources
test/                         Pure pytest, no ROS or hardware
```

Imports run one way: `roboclaw/` uses `teleop/speed_limits`, `calibration/`
uses `roboclaw/`, and nothing imports `calibration/`.

---

## Nodes

### `roboclaw_driver_node`

Subscribes to `/cmd_vel`, clamps it to `max_vx`/`max_vy`/`max_omega`, converts
it to per-wheel counts/s and writes both controllers at `control_rate` (20 Hz).
A command with a non-finite component is dropped.

Separately reads all four encoders and publishes **raw counts** on
`roboclaw/wheel_encoders` at 30 Hz. Counts-to-metres conversion lives in
`wheel_odometry_node`; this node only does hardware access.

At startup it:

1. Arms each controller's serial timeout (`hardware_stop_timeout`) and reads it
   back. If either will not arm or confirm, **the driver refuses to start**.
2. Reads each controller's velocity PID and QPPS. A failed read falls back to
   7590 with a warning; mismatched or implausible values also warn.

### `teleop_joy_node`

Converts `sensor_msgs/Joy` into `/cmd_vel_joy`, scaling full stick deflection
to `max_vx` / `max_vy` / `max_omega`.

**It goes silent when the deadman is released**, after `release_hold` (0.5 s)
of zeros. The silence lets `twist_mux` fall through to autonomy; streaming
zeros would pin the mux to teleop. The zeros make the driver brake now instead
of waiting out its watchdog.

### `estop_node`

Engaging publishes two things:

| Topic | twist_mux | Why |
|---|---|---|
| `/cmd_vel_estop` (zero Twist) | priority **250** | Starts the driver's ramp at once (about 0.09 m from 0.40 m/s). It sits above the lock so the lock does not block it |
| `/cmd_vel_lock` (Bool heartbeat, 20 Hz) | lock **200** | Blocks teleop and autonomy. Published false as well as true: if this node dies, twist_mux's 0.5 s lock timeout engages the lock by itself |

| Action | Input |
|---|---|
| Engage | L shoulder (button 4), or `true` on `/estop/request` |
| Clear | Hold Start (button 7) for `clear_hold` (1.0 s). Releasing early restarts the hold |

`/estop/request` can only engage. Clearing always takes the physical hold.

> **With `estop_node` not running, nothing drives the rover.** The lock is a
> heartbeat, so its absence counts as engaged.
>
> **The latch lives in memory.** Restarting the node clears it, and the rover
> is drivable again the moment it comes back.

### Collision monitor

Nav2's `collision_monitor` sits between `autonomy_mux` and `twist_mux`. It
checks every autonomous command (RL policy or Nav2). **The joystick is not
checked**, so the operator can always drive out of a tight spot.

| Behaviour | How |
|---|---|
| Slows before contact | Each command is simulated forward; speed is capped at (distance to contact) / 1.2 s |
| Leaves room to back off | Outside the 0.25 m half-width box, only motion toward an obstacle is limited |
| Can hold the rover in place | 3 sensor points inside the box stop autonomy in every direction. Free it with the joystick. Nav2's global footprint is the same box |
| Covers strafing and rotation | Uses the full twist and the footprint's corners |
| Keeps off people | `/people/keep_out` disks from `person_obstacles` must not enter the footprint |
| Fails safe | Any source silent for `source_timeout` (1 s), or TF missing: autonomy stops |
| Sees low and high obstacles | ZED cloud from 36 mm above the floor to 0.5 m above the axle |
| Remembers what left view | Lethal local-costmap cells within 1.5 m, as 3x3 points per cell. A low object under the laser leaves the ZED's view inside its 0.3 m depth floor; without this the rover drove into it at ~0.1 m/s |
| Needs Nav2 | No local costmap means `/costmap_obstacles` is silent, so autonomy stays stopped |

In `sim_pkg`, driving at a wall at 0.35 m/s gives full speed until about 0.9 m
out, a smooth ramp down, and a stop about 7 cm short of the footprint.

| Known gap | Why |
|---|---|
| Blind directly behind | The laser's rear 90 degrees is its dead zone, and the ZED faces forward |
| Low obstacles never seen from afar | The costmap only remembers what the ZED saw beyond its 0.3 m depth floor; a low object met from the side or behind is still invisible |
| Gaps under about 0.70 m | The 0.25 m half-width box plus 5 cm costmap cells leave ~2 cm each side; the rover may stop in the gap (safe, but stuck) |

---

## Stops

| Stop | Runs in | Trigger | Distance from 0.40 m/s |
|---|---|---|---|
| Deadman released | `teleop_joy` | `/joy` arrives with the button up | about 0.09 m |
| E-stop | `estop_node` | L pressed, or `/estop/request` | about 0.09 m |
| `/joy` stale (Bluetooth drop, pad off) | `teleop_joy` | `joy_timeout` (0.5 s) with the last command still held | **about 0.28 m** |
| `/cmd_vel` stale (teleop or mux dies) | driver | `cmd_timeout` (0.5 s), then ramped stop | about 0.28 m |
| **Driver dead or serial link wedged** | **the RoboClaws** | `hardware_stop_timeout` (0.3 s) | about 0.12 m |
| Shutdown (Ctrl+C) | driver | Zero duty, sent once, unchecked | Weakest: unramped, no holding torque |

At 5126 counts/m, `drive_accel` 5000 counts/s² is about 0.98 m/s², so braking
from 0.40 m/s takes about 0.41 s and 0.08 m. Recompute this table, and the
comments in `config/roboclaw.yaml`, whenever `max_vx` or `drive_accel` changes.

> **The hardware stop is the only one outside this process.** Every other stop
> reaches the wheels through `roboclaw_driver_node`, and a RoboClaw holds its
> last speed command forever. Any packet refreshes the hardware timeout,
> including the 30 Hz encoder reads, so it covers "driver dead" and "link
> dead", not "writes failing while reads succeed". `hardware_stop_timeout: 0`
> disables it, with a loud warning.

> **A dropped gamepad link hands control to autonomy.** Once teleop goes
> silent, `twist_mux` falls through to `/cmd_vel_safe`. If the RL policy or
> Nav2 is running, the rover brakes, pauses (about 1.5 s), then carries on
> toward its goal. Losing the gamepad mid-override is not a stop.

None of these replaces a physical kill switch. Be ready to cut power.

---

## Configuration

### `config/roboclaw.yaml` (`roboclaw_driver`)

| Parameter | Value | Notes |
|---|---|---|
| `left_port` / `right_port` | `/dev/roboclaw_left` / `_right` | Stable names from the udev rule |
| `left_address` / `right_address` / `baud` | 128 / 128 / 115200 | Must match the controllers' own settings |
| `wheel_radius` / `counts_per_rev` | 0.076 m / 2448.0 | **Must match `wheel_odometry.yaml`** |
| `wheelbase` / `track_width` | 0.220 / 0.330 m | Same |
| `max_vx` / `max_vy` / `max_omega` | 0.40 m/s / 0.40 m/s / 0.8 rad/s | Clamp on `/cmd_vel`, about 27 % of top speed |
| `drive_accel` | 5000 counts/s² | Also the deceleration for every stop |
| `cmd_timeout` | 0.5 s | Ramped stop if `/cmd_vel` goes stale |
| `hardware_stop_timeout` | 0.3 s | Controllers' own serial timeout, 0 disables |
| `control_rate` / `encoder_publish_rate` | 20 / 30 Hz | Write / read rates |
| `invert_*` (x4) | all `false` | Command-direction signs |

The geometry keys are checked: `test/test_shared_geometry.py` fails if
`wheel_radius`, `wheelbase`, `track_width` or `counts_per_rev` differ from
`wheel_odometry.yaml`. A mismatch would make commanded and reported velocity
disagree by that factor. The `invert_*` flags are a separate write path from
the odometry's read flags; verify each on the bench.

### `config/teleop.yaml` (`teleop_joy`)

| Parameter | Value | Notes |
|---|---|---|
| `axis_vx` / `axis_vy` | 1 / 0 | Left stick Y / X |
| `axis_omega` | 3 | Right stick X |
| `deadman_button` | 5 | R shoulder, must be held |
| `max_vx` / `max_vy` / `max_omega` | 0.40 / 0.40 / 0.8 | At full deflection |
| `deadzone` | 0.08 | Fraction of stick travel treated as centred |
| `joy_timeout` | 0.5 s | Zero if `/joy` goes silent |
| `release_hold` | 0.5 s | Zeros after deadman release, then silence |

**Keep teleop's limits at or below the driver's**, or the stick goes dead over
part of its travel. Raise both together.

8BitDo button and axis indices shift between X-input, D-input and Switch modes.
Confirm with `ros2 topic echo /joy` before trusting them.

### Launch arguments

| File | Argument | Default | Effect |
|---|---|---|---|
| `roboclaw_driver.launch.py` | `driver` | `true` | `false` starts muxes and e-stop without the serial driver ([`sim_pkg`](../sim_pkg/README.md) uses this) |
| | `collision_monitor` | `true` | `false` sends autonomy to `twist_mux` unchecked. Bench only, wheels off the ground |
| | `people` | `true` | `false` drops the person source (simulation) |
| | `source_timeout` | `1.0` | Seconds a sensor may be silent. Raise only in simulation |
| `joy_teleop.launch.py`, `teleop.launch.py` | `joy_dev` | `/dev/input/js0` | Gamepad device |

---

## Setup

### 1. Stable serial port names

`/dev/ttyACM*` renumbers on replug, which silently swaps left and right. The
two RoboClaws have **no unique USB serial number**, so a udev rule matches the
physical USB port:

| Controller | USB port | Name |
|---|---|---|
| Left | `1-4.4` | `/dev/roboclaw_left` |
| Right | `1-4.3` | `/dev/roboclaw_right` |

The rule lives in `wheel_odometry`:

```bash
sudo cp src/perception_pkg/wheel_odometry/udev/99-roboclaw.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
ls -l /dev/roboclaw_*
```

It also sets `MODE=0666`, so no `dialout` group is needed.

> **Keep each RoboClaw in its current socket.** If you move one, find the new
> port with `udevadm info -n /dev/ttyACM0 | grep DEVPATH` and update
> `KERNELS==` in the rule.

### 2. Pair and check the gamepad

Pair the 8BitDo SN30 Pro over Bluetooth, staying in one mode. Then:

```bash
ros2 run joy joy_node
ros2 topic echo /joy
```

Move each stick and press each button; update the indices in
`config/teleop.yaml` and `config/estop.yaml` if they differ. Safe with the rover
powered: nothing moves unless the deadman is held.

### 3. Calibrate (wheels off the ground)

```bash
ros2 run low_level_control_pkg wheel_monitor               # read-only sign check
ros2 run low_level_control_pkg calibrate_qpps --duty 0.3   # cautious dry run
ros2 run low_level_control_pkg calibrate_qpps              # full duty, measures QPPS
```

`calibrate_qpps` drives one motor at a time, because mecanum's three body
degrees of freedom cannot isolate a single wheel. Stop the driver first.

---

## Build

```bash
sudo apt install ros-jazzy-joy ros-jazzy-twist-mux ros-jazzy-nav2-collision-monitor \
  ros-jazzy-nav2-lifecycle-manager python3-serial
cd ~/helios_ws
colcon build --packages-select low_level_control_pkg --symlink-install
source install/setup.bash
```

## Run

With the full stack (see [launch_helios.md](../../launch_helios.md)):

```bash
ros2 launch low_level_control_pkg roboclaw_driver.launch.py   # exactly once
ros2 launch low_level_control_pkg joy_teleop.launch.py
```

Standalone bench test (includes the driver):

```bash
ros2 launch low_level_control_pkg teleop.launch.py
```

**Hold R to drive.** Left stick moves and strafes, right stick rotates. Press L
to e-stop; hold Start to clear.

## Test

```bash
cd ~/helios_ws
python3 -m pytest src/low_level_control_pkg/test -v
```

| Test file | Covers |
|---|---|
| `test_mecanum_kinematics.py` | Wheel mixing, unit conversion, ceiling scaling, inversions |
| `test_roboclaw_driver.py` | Packet framing, CRC, retries, serial-timeout arming against a fake port |
| `test_speed_limits.py` | QPPS ceiling resolution and warnings |
| `test_estop_state.py` | Latch engage, full clear hold, hold restart on early release |
| `test_shared_geometry.py` | Driver and odometry YAMLs share the same geometry |

No hardware or ROS environment needed.

---

## Verify on the rover

| Check | Command or action | Expect |
|---|---|---|
| Controllers connected | `ls -l /dev/roboclaw_*`, driver log | Hardware stop armed, QPPS near 7590 on both |
| Encoders | `ros2 topic hz roboclaw/wheel_encoders` | About 30 Hz; counts change when a wheel is turned |
| Joystick | `ros2 topic echo /cmd_vel_joy` | Silent until R is held. Silent while held means a wrong `deadman_button` |
| E-stop latches | Press L, release, then tap Start | `/estop/engaged` stays `true`; only a 1 s hold clears it |
| Directions (wheels up) | Left stick forward / left, right stick left | All forward / diagonal pairs opposed / left wheels back, right forward |
| Speed scale | Command 0.2 m/s over a 2 m line | About 10 s. Otherwise `wheel_radius` or `counts_per_rev` is wrong (and so is odometry) |
| Every stop (wheels up) | Release R, power off the pad, kill teleop | Wheels stop each time |

One wheel wrong is an `invert_*` flag in `roboclaw.yaml`. All wrong usually
means a stick axis; fix it with `invert_vx` etc. in `teleop.yaml`. If any stop
fails, do not put the rover on the floor.

---

## Related

- [`perception_pkg/wheel_odometry`](../perception_pkg/wheel_odometry/README.md):
  consumes `roboclaw/wheel_encoders`; holds the udev rule
- [`helios_description`](../helios_description/README.md): same geometry
  constants
