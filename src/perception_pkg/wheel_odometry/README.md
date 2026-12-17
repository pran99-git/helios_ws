# wheel_odometry

Turns raw wheel encoder counts into an estimate of how the rover moved.

One node, `wheel_odometry_node`. It reads four raw encoder counters, applies
mecanum kinematics to recover the body motion, integrates that into a pose,
and publishes `nav_msgs/Odometry` on `/wheel/odometry` for the EKF.

> **This node never touches the motor controllers.** All RoboClaw serial I/O
> belongs to `roboclaw_driver_node` in
> [`low_level_control_pkg`](../../low_level_control_pkg/README.md). This node
> only consumes that driver's topic.

---

## Architecture

```
  low_level_control_pkg                 wheel_odometry                        sensor_fusion
  ─────────────────────                 ──────────────                        ─────────────
  roboclaw_driver_node                  wheel_odometry_node
        │                               ┌──────────────────────────┐
        │ roboclaw/wheel_encoders ────► │ counts -> metres per wheel│
        │ JointState, raw counts,       │ mecanum forward kinematics│
        │ stamped at read time          │ midpoint pose integration │
        │                               └────────────┬─────────────┘
        │                                            │ /wheel/odometry
        │                                            ▼
        │                                    ekf_filter_node (odom0: vx, vy, vyaw)
```

| Direction | Package | Topic | Relation |
|---|---|---|---|
| Upstream | [`low_level_control_pkg`](../../low_level_control_pkg/README.md) | `roboclaw/wheel_encoders` | `sensor_msgs/JointState`, `position[]` = raw counts, named by corner |
| Downstream | [`sensor_fusion`](../sensor_fusion/README.md) | `/wheel/odometry` | The EKF fuses only the twist (`vx`, `vy`, `vyaw`) |
| Optional | | TF `odom -> base_link` | Off in the real stack; the EKF owns that transform |
| Shared geometry | [`helios_description`](../../helios_description/README.md), `low_level_control_pkg` | | Same wheel constants; see [Geometry](#geometry-is-shared) |

There is no rate parameter. One odometry message goes out per encoder message,
so the rate is the driver's `encoder_publish_rate` (30 Hz).

---

## How it works

### Mecanum kinematics

Each mecanum wheel's angled rollers contribute to forward motion, sideways
motion and rotation at once, so all four wheels are combined. With per-wheel
displacements `d_fl, d_fr, d_rl, d_rr` and lever arm
`L = (wheelbase + track_width) / 2`:

```
forward     dx = ( d_fl + d_fr + d_rl + d_rr) / 4
sideways    dy = (-d_fl + d_fr + d_rl - d_rr) / 4
rotation    dθ = (-d_fl + d_fr - d_rl + d_rr) / (4·L) · yaw_scale
```

All four equal means forward; diagonal pairs opposed means strafe; left pair
opposed to right pair means spin. The pose `(x, y, θ)` is integrated using
the midpoint heading of each step. This is the exact inverse of
`low_level_control_pkg`'s `mecanum_kinematics`; change one and check the
other.

### Timing

Velocity is displacement divided by the time between two encoder messages.
That time comes from the message **header stamp**, which the driver sets when
it reads the encoders, so delivery jitter does not turn into speed spikes. A
zero stamp falls back to arrival time. Messages with a non-increasing stamp
are skipped, and their counts roll into the next step.

### Why the EKF fuses only velocities

Dead reckoning drifts: every slip is added to the total and never corrected.
Mecanum wheels slip most sideways, so `vy` is the noisiest output. The EKF
takes this node's velocities, weighs them against the ZED's using the
covariances in the config, and integrates its own position.

---

## Files

| File | Role |
|---|---|
| `wheel_odometry/mecanum_odometry.py` | The maths, no ROS imports: `validate_geometry`, `meters_per_count`, `lever_arm`, `body_displacement`, `PlanarPose`, `yaw_to_quaternion_zw` |
| `wheel_odometry/wheel_odometry_node.py` | Thin ROS adapter: parameters, pub/sub, message conversion |
| `config/wheel_odometry.yaml` | Geometry, encoder counts, sign flags, covariances |
| `launch/wheel_odometry.launch.py` | Starts the node; `config_file:=` selects another YAML |
| `udev/99-roboclaw.rules` | Stable `/dev/roboclaw_left` and `/dev/roboclaw_right` names, used by the RoboClaw driver; install steps are in the [`low_level_control_pkg` README](../../low_level_control_pkg/README.md) |

Corners are matched by name (`front_left`, `front_right`, `rear_left`,
`rear_right`). Which motor channel is which corner is decided by the driver,
not here. The `invert_*` flags fix sign, not identity.

`mecanum_odometry.body_displacement` is also tested from `sim_pkg`, which
uses it in its drive model.

---

## Configuration

| Parameter | Value | Unit | Meaning |
|---|---|---|---|
| `encoder_topic` | `roboclaw/wheel_encoders` | | Where counts come from |
| `wheel_radius` | 0.076 | m | 152 mm mecanum wheel |
| `wheelbase` | 0.220 | m | Front to rear wheel centres |
| `track_width` | 0.330 | m | Left to right wheel centres |
| `counts_per_rev` | 2448.0 | counts | Per **wheel** revolution: 12 PPR × 4 (quadrature) × 51 (gearbox) |
| `yaw_scale` | 1.032 | | Correction on the rotation term only; see below |
| `invert_*` (×4) | `false` | | Flip a wheel that counts down when driven forward |
| `publish_tf` | `true` | | Bring-up overrides it to `false` |
| `pose_covariance_diagonal` | `[0.01, 0.05, 1e+6, 1e+6, 1e+6, 0.05]` | m², rad² | Not fused by the EKF |
| `twist_covariance_diagonal` | `[0.01, 0.05, 1e+6, 1e+6, 1e+6, 0.5]` | (m/s)², (rad/s)² | How much the EKF trusts each velocity |

Covariance order is `[x, y, z, roll, pitch, yaw]`. `1e+6` means "ignore":
wheels cannot observe z, roll or pitch. Write the exponent signed: strict
YAML 1.1 (PyYAML) reads `1e6` as a string.

**`yaw_scale = 1.032`.** Rollers slip laterally while turning, so the
effective lever arm is shorter than the geometric 0.275 m and the model
under-reports yaw. Three in-place spins against the de-biased ZED gyro gave
wheel/truth ratios of 0.9687, 0.9702 and 0.9670 (mean 0.9686), so
`yaw_scale = 1/0.9686`. It was calibrated on pure rotation only. Set it to
1.0 to disable.

**Twist `vyaw` variance is 0.5.** Wheel yaw on mecanum carries a scale bias,
and bias integrates rather than averaging out. Against the ZED's 0.01, the
50:1 ratio lets the visual-inertial odometry own yaw while the wheels remain a
fallback if the camera loses tracking. The full ratio table is in the
[`custom_covariance` README](../camera/custom_covariance/README.md#tuning).

**`vy` variance is 5× `vx`.** Lateral motion comes entirely from the free
rollers, and the per-wheel PID cannot tell that the body went sideways. The
EKF leans on the ZED for lateral velocity and on the wheels longitudinally.

### Geometry is shared

`wheel_radius`, `wheelbase`, `track_width` and `counts_per_rev` also live in
`low_level_control_pkg/config/roboclaw.yaml`, and the wheel geometry in
`helios_description/urdf/base.xacro`. They are not shared automatically.
`low_level_control_pkg/test/test_shared_geometry.py` fails if the two YAML
files disagree. Re-measuring the rover means editing all three.

---

## Build and run

```bash
cd ~/helios_ws
colcon build --packages-select wheel_odometry --symlink-install
source install/setup.bash
```

On the robot it runs as part of the sensor bring-up, with `publish_tf: false`:

```bash
ros2 launch sensor_fusion bringup.launch.py
```

Standalone, for calibration (needs the RoboClaw driver for counts):

```bash
ros2 launch low_level_control_pkg roboclaw_driver.launch.py   # terminal 1
ros2 launch wheel_odometry wheel_odometry.launch.py           # terminal 2
```

---

## Calibration

Do this once per rover, and again after changing wheels, gearboxes or wiring.

| Step | Setup | Do | Pass | Fix |
|---|---|---|---|---|
| 1. Signs | Wheels off the ground | `ros2 run low_level_control_pkg wheel_monitor`, turn each wheel forward by hand | Every corner reads positive, and only its own row changes | Negative: set that `invert_*` to `true`. Wrong row: fix the wiring or the driver's channel map |
| 2. Linear | On the ground, 1.0 m marked line | Restart the node, push the rover along the line, `ros2 topic echo /wheel/odometry --once` | `pose.position.x` ≈ 1.0 (about 2% is normal) | Scale `counts_per_rev` by `reported / actual`. About 10% off means a wrong constant |
| 3. Rotation | On the ground, after step 2 passes | Spin in place through a known angle | Yaw matches | Multiply `yaw_scale` by `actual / reported`. Never change the geometry for this: the driver shares it |

---

## Verify

```bash
ros2 topic hz roboclaw/wheel_encoders     # ~30 Hz; silence means the driver is not running
ros2 topic hz /wheel/odometry             # matches the encoder rate
ros2 topic echo /wheel/odometry --field twist.twist
```

Forward gives `linear.x` positive, strafe left gives `linear.y` positive,
counter-clockwise gives `angular.z` positive. A backwards sign is an
`invert_*` flag.

With the full stack running, this node must not publish TF:

```bash
ros2 topic info /tf --verbose | grep -c "Node name: wheel_odometry"   # expect 0
```

---

## Limitations

| Limitation | Consequence |
|---|---|
| Dead reckoning | Drifts without bound; only meaningful fused with the ZED |
| `yaw_scale` is one scalar | Calibrated on pure rotation; combined motions are only approximately corrected |
| No spike filtering | A bad encoder sample becomes a velocity spike, and the EKF has no rejection gate on `odom0` |
| Encoders only | Commands never pass through this node |
