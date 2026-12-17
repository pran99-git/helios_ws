# sensor_fusion

Fuses wheel odometry and the ZED's visual-inertial odometry into one motion
estimate, and owns the launch file that brings up the whole sensing layer.

It produces `/odometry/filtered` and the `odom -> base_link` transform, then
stops. It starts no mapper.

---

## Architecture

```
  wheel_odometry_node ── /wheel/odometry ─────────────┐ odom0: vx, vy, vyaw
                                                      ▼
  ZED wrapper ── /zed/zed_node/odom ──► zed_odom_covariance ──► /zed/odom_with_cov
                                                      │ odom1: vx, vy, vyaw
                                                      ▼
                                      ┌──────────────────────────────┐
                                      │ ekf_filter_node              │
                                      │ robot_localization, 30 Hz    │
                                      └──────────────┬───────────────┘
                                                     │
                         /odometry/filtered + TF odom -> base_link
                                                     ▼
            mapping_localization_pkg, navigation_pkg, rl_pkg, sim_pkg
```

| Direction | Package | Interface |
|---|---|---|
| Upstream | [`wheel_odometry`](../wheel_odometry/README.md) | `/wheel/odometry` |
| Upstream | [`custom_covariance`](../camera/custom_covariance/README.md) | `/zed/odom_with_cov` (never the raw wrapper topic) |
| Upstream | [`helios_description`](../../helios_description/README.md) | `base_link -> sensors, wheels` via `robot_state_publisher` |
| Downstream | [`mapping_localization_pkg`](../../mapping_localization_pkg/README.md) | slam_toolbox, AMCL, RTAB-Map read `odom -> base_link` and `/odometry/filtered` |
| Downstream | [`navigation_pkg`](../../navigation_pkg/README.md), `rl_pkg` | `/odometry/filtered` for velocity feedback |

---

## Why fuse

| Source | Good at | Bad at |
|---|---|---|
| Wheel encoders | Always available, smooth short-term | Slips, especially sideways on mecanum |
| ZED visual-inertial | No slip, accurate yaw | Fails in dark or featureless spaces |

An EKF keeps a state estimate and its uncertainty, and pulls the estimate
toward each measurement in proportion to how much that source is trusted. The
trust comes from each message's covariance; the ratio between the two sources
is tabled in the [`custom_covariance` README](../camera/custom_covariance/README.md#tuning).

Two decisions shape the config:

- **Only velocities are fused.** Both sources' positions drift; velocities do
  not accumulate error. Both `odom0` and `odom1` enable exactly `vx`, `vy`,
  `vyaw`, and the EKF integrates position itself.
- **The IMU is not a separate input.** The ZED's odometry is already
  visual-*inertial*. Adding the raw IMU would count it twice. The `imu0` block
  in `ekf.yaml` stays commented out; enable it only if the ZED's own IMU fusion
  is turned off.

---

## Transform ownership

Every transform has exactly one publisher. Two publishers raise no error; the
pose just flickers between two answers.

```
map ──[mapping layer]──► odom ──[this EKF]──► base_link ──[URDF]──► sensors
```

| Transform | Sole publisher |
|---|---|
| `map -> odom` | `mapping_localization_pkg` (one of slam_toolbox, AMCL, RTAB-Map) |
| `odom -> base_link` | `ekf_filter_node`, this package |
| `base_link -> sensors, wheels` | `robot_state_publisher` |

`bringup.launch.py` stops the two other candidates: `wheel_odometry_node` gets
`publish_tf: False`, and the ZED wrapper gets `publish_tf:=false`. Both still
publish their topics.

---

## Files

| File | Role |
|---|---|
| `config/ekf.yaml` | All EKF tuning; the substance of this package |
| `launch/bringup.launch.py` | The whole sensing layer; the one you run |
| `launch/ekf.launch.py` | Only `ekf_filter_node` with `ekf.yaml`; restart the filter after editing tuning |
| `rviz/visual_odometry_with_lidar.rviz` | Camera cloud and laser together in `base_link` |

Per-sensor configuration lives beside each sensor, not here:
[`zed_custom_tuning`](../camera/zed_custom_tuning/README.md),
[`custom_covariance`](../camera/custom_covariance/README.md),
[`person_obstacles`](../camera/person_obstacles/README.md) and
[`custom_config`](../lidar/custom_config/README.md).

### `config/ekf.yaml`

| Parameter | Value | Why |
|---|---|---|
| `frequency` | 30.0 Hz | Output and TF rate |
| `sensor_timeout` | 0.2 s | Without input the filter predicts only |
| `two_d_mode` | true | Flat floors: z, roll, pitch forced to zero |
| `world_frame` | `odom` | Local, continuous filter; the map frame is the mapping layer's job |
| `publish_tf` | true | Owns `odom -> base_link` |
| `transform_time_offset` | 0.02 s | Keep small; see below |
| `smooth_lagged_data` | true | Rewinds and applies late ZED messages at their own stamp |
| `history_length` | 0.3 s | Rewind window; 4x the ZED's p90 lag |
| `odom1_twist_rejection_threshold` | 5.0 | Mahalanobis gate on the ZED; `odom0` has none |
| Process and initial covariances | defaults | Not tuned |

**`transform_time_offset` is lag, not extrapolation.** It relabels the same
pose with a later stamp. At 0.1 s it misplaced every scan by `yaw_rate x 0.1`
(4.8 deg at 0.83 rad/s) and doubled walls during turns. Do not raise it to fix
"extrapolation into the future"; check `smooth_lagged_data` instead.

**Input lag, measured header stamp to arrival:**

| Input | Median | p90 | Max |
|---|---|---|---|
| `/wheel/odometry` | 1.6 ms | | |
| `/zed/odom_with_cov` | 58.1 ms | 69 ms | 315 ms |

**The rejection gate.** At the ZED's `vyaw` variance 0.01, a threshold of 5.0
rejects yaw-rate disagreement beyond 0.5 rad/s (28.6 deg/s). That survives the
transient disagreement at the start and end of a turn and still catches a gross
VIO failure. The value is not yet set from a measured innovation distribution.
Gross VIO speed glitches are already dropped upstream by
`zed_odom_covariance_node` (`max_speed` 1.0 m/s).

### `launch/bringup.launch.py`

Starts, in order:

| # | What | Condition |
|---|---|---|
| 1 | `helios_description` (`robot_state_publisher`, RViz if `rviz:=true`) | always |
| 2 | `wheel_odometry_node`, `publish_tf: False` | always |
| 3 | ZED wrapper: `camera_model:=zed2i`, `publish_tf:=false`, `publish_imu_tf:=true`, `enable_ipc:=false`, `ros_params_override_path` = `zed_overrides.yaml` | `camera:=true` |
| 3b | `zed_odom_covariance_node` | `camera:=true` |
| 3c | `person_obstacles_node` | `camera:=true` |
| 4 | Hokuyo via `custom_config`'s `lidar.launch.py`, `node_name:=urg_node2` | `lidar:=true` |
| 5 | `ekf.launch.py` | always |

| Argument | Default |
|---|---|
| `camera` | `true` |
| `lidar` | `true` |
| `rviz` | `false` |

Non-obvious settings (each is commented in the file):

- **`enable_ipc:=false` is required.** With IPC on, the wrapper republishes the
  camera's fixed internal frames as dynamic TF from its depth thread. Under
  load they go stale and timestamped lookups into the camera chain fail, which
  makes RTAB-Map drop frames.
- **`publish_imu_tf:=true`** gives RTAB-Map the static camera-to-IMU transform
  it needs to use `/zed/zed_node/imu/data`. It adds no odom or map TF.
- **`node_name:=urg_node2` is passed explicitly.** Launch configurations leak
  between sibling includes, and the ZED include sets `node_name` first.

> `camera:=false` also stops `person_obstacles`. The collision monitor then
> has no people source and stops all autonomous motion by design.

---

## Build

```bash
sudo apt install ros-jazzy-robot-localization
cd ~/helios_ws
colcon build --packages-select sensor_fusion --symlink-install
source install/setup.bash
```

With `--symlink-install`, `ekf.yaml` edits take effect on the next launch.

## Run

```bash
ros2 launch sensor_fusion bringup.launch.py               # the normal command
ros2 launch sensor_fusion bringup.launch.py camera:=false # wheels only
ros2 launch sensor_fusion ekf.launch.py                   # only the EKF, drivers already running
```

**Keep the rover still for the first ~5 s.** The ZED aligns to gravity at
startup. A one-off "failed to meet update rate" warning at startup is normal.

Mapping runs separately on top; see the
[`mapping_localization_pkg` README](../../mapping_localization_pkg/README.md)
and [`launch_helios.md`](../../../launch_helios.md).

---

## Verify

```bash
ros2 topic hz /wheel/odometry          # ~30 Hz
ros2 topic hz /zed/odom_with_cov       # ~30 Hz, what odom1 fuses
ros2 node info /ekf_filter_node        # both inputs listed as subscriptions
ros2 topic hz /odometry/filtered       # ~30 Hz
ros2 topic info /tf --verbose | grep "Node name"   # no wheel_odometry or ZED node
ros2 run tf2_tools view_frames         # one tree: odom -> base_link -> sensors
```

The EKF publishes even when starved, so check the inputs first.
`/zed/odom_with_cov` silent while `/zed/zed_node/odom` publishes means
`zed_odom_covariance_node` is down.

| Check | Expect |
|---|---|
| Rover stationary | Velocities ~0, pose does not creep |
| Push forward ~1 m | `pose.pose.position.x` rises by ~1 m |
| Spin in place | Orientation changes, position stays |
| RViz, Fixed Frame `odom`, `rviz:=true` | Scan stays locked to the walls while moving |

---

## Tuning

| Symptom | Look at |
|---|---|
| Fused track follows one input exactly | That input's covariance, or the other is being rejected by the gate |
| Off-axis pull while strafing | Raise wheel `vy` variance in `wheel_odometry.yaml` |
| Heading drift in `odom` | Expected; the mapping layer corrects it in `map` |
| Jumpy estimate | `process_noise_covariance` (still at defaults) |
| Walls smear or double during turns | `transform_time_offset`, keep 0.02 |
| "Extrapolation into the future" on camera data | `smooth_lagged_data` and `history_length`, not the offset |
