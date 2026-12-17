# custom_covariance

Gives the ZED 2i's odometry a real twist covariance, so the EKF can fuse it.

One node, `zed_odom_covariance_node`. It sits beside the `zed-ros2-wrapper`
submodule in `camera/` but is our code, outside the submodule boundary, so
`git submodule update` never reverts it.

---

## Architecture

```
  zed-ros2-wrapper                custom_covariance                  sensor_fusion
  ────────────────                ─────────────────                  ─────────────
  /zed/zed_node/odom  ──────►  zed_odom_covariance_node  ──────►  /zed/odom_with_cov ──► ekf.yaml odom1
  twist.covariance = 0           1. drop if speed > 1.0 m/s        twist.covariance from
                                 2. replace twist.covariance       config/zed_odom_covariance.yaml
                                 3. republish
```

| Direction | Package | Topic | Relation |
|---|---|---|---|
| Upstream | `zed_wrapper` (submodule) | `/zed/zed_node/odom` | `nav_msgs/Odometry` with an all-zero twist covariance |
| Downstream | [`sensor_fusion`](../../sensor_fusion/README.md) | `/zed/odom_with_cov` | The EKF's `odom1` input; fuses `vx`, `vy`, `vyaw` |
| Caller | `sensor_fusion/launch/bringup.launch.py` | | Starts this node whenever `camera:=true` |

| File | Purpose |
|---|---|
| `custom_covariance/zed_odom_covariance_node.py` | The node |
| `config/zed_odom_covariance.yaml` | Topics, covariance diagonal, `max_speed` |

---

## Why it exists

The ZED wrapper publishes `/zed/zed_node/odom` with `twist.covariance` left
as all zeros. No parameter changes it: the SDK's `sl::Pose` has a pose
covariance but no velocity covariance to copy.

The EKF fuses only the twist of this message. Fed the raw topic,
`robot_localization` substitutes a variance of `1e-9`:

| Effect, measured with `robot_localization`'s debug output | Raw topic | Through this node |
|---|---|---|
| "very small error covariance" warnings | 34044 in ~30 s | 0 |
| Kalman gain `vx` / `vy` / `vyaw` | 1.0 / 1.0 / 1.0 | 0.169 / 0.169 / 0.197 |
| Twist measurements rejected by the Mahalanobis gate | ~20% | 0.6% |

A gain of 1.0 means the camera overwrote the wheel odometry instead of being
blended with it. Those warnings only reach the debug stream, never the
console.

**It cannot be fixed in `ekf.yaml`.** `robot_localization` has no per-input
measurement covariance parameter. Covariance can only arrive on the message.

---

## What the node does

For each message:

1. **Drops VIO glitches.** If the horizontal speed `hypot(vx, vy)` exceeds
   `max_speed` (1.0 m/s), or is NaN, the message is discarded and a throttled
   warning counts the drops. The rover is capped at 0.40 m/s, and recorded
   glitches exceed 30 m/s. The EKF's rejection gate is deliberately loose, so
   these are filtered here.
2. **Replaces `twist.covariance`** with the configured diagonal. All 36
   entries are zeroed first, so no upstream off-diagonal terms mix in.
3. **Republishes** with header, `child_frame_id`, pose, pose covariance and
   twist values untouched. The pose covariance is real SDK data and is not
   fused anyway.

Safeguards:

| Check | Behaviour |
|---|---|
| Diagonal not 6 entries, or any entry `<= 0` | Refuses to start (`RuntimeError`) |
| Incoming `twist.covariance` non-zero | Warns once: Stereolabs now provides it, and this node may no longer be needed |
| Nothing republished 10 s after start | Warns once: wrong topic, or camera not running |

Both topics use RELIABLE QoS to match the wrapper.

---

## Tuning

`config/zed_odom_covariance.yaml` is meant to be read beside
`wheel_odometry/config/wheel_odometry.yaml`. The **ratio between the two is
the whole fusion policy**: the EKF has no other way to decide which sensor to
believe.

| Axis | Wheel | ZED | EKF leans on | Why |
|---|---|---|---|---|
| `vx` | 0.01 | 0.02 | Wheels, 2:1 | Encoders are direct in straight-line rolling |
| `vy` | 0.05 | 0.02 | ZED, 2.5:1 | Lateral wheel data comes from free rollers; VIO sees the body move |
| `vyaw` | 0.5 | 0.01 | ZED, 50:1 | VIO includes the IMU's gyro; wheel yaw carries a scale bias that integrates |

Unused axes are `1.0e+6`. Write the exponent signed: strict YAML 1.1 reads
`1.0e6` as a string.

| Parameter | Default | Unit | Meaning |
|---|---|---|---|
| `input_topic` | `/zed/zed_node/odom` | | Wrapper's odometry |
| `output_topic` | `/zed/odom_with_cov` | | What `ekf.yaml` `odom1` subscribes to |
| `twist_covariance_diagonal` | `[0.02, 0.02, 1e+6, 1e+6, 1e+6, 0.01]` | (m/s)², (rad/s)² | `vx, vy, vz, vroll, vpitch, vyaw` |
| `max_speed` | `1.0` | m/s | Faster messages are dropped as glitches |

> **Do not derive the covariances from a stationary recording.** Parked, the
> camera reports ~2e-5 m/s of noise, which gives a variance of ~1e-9: the
> original bug. Refine them from a moving run.

---

## Build and run

```bash
cd ~/helios_ws
colcon build --packages-select custom_covariance --symlink-install
source install/setup.bash
```

`ros2 launch sensor_fusion bringup.launch.py` starts it with the camera.
Standalone:

```bash
ros2 run custom_covariance zed_odom_covariance_node --ros-args \
    --params-file $(ros2 pkg prefix --share custom_covariance)/config/zed_odom_covariance.yaml
```

Verify:

```bash
ros2 topic echo /zed/zed_node/odom  --field twist.covariance --once   # all zeros
ros2 topic echo /zed/odom_with_cov  --field twist.covariance --once   # diagonal set
ros2 topic hz /zed/odom_with_cov                                      # ~30 Hz
```

---

## Related

| Package | Why |
|---|---|
| [`sensor_fusion`](../../sensor_fusion/README.md) | `odom1` must point at `/zed/odom_with_cov`, never the raw topic |
| [`wheel_odometry`](../../wheel_odometry/README.md) | The other half of the covariance ratio |
| [`zed_custom_tuning`](../zed_custom_tuning/README.md) | The ZED's parameter overrides |
