# zed_custom_tuning

Our parameter overrides for the ZED 2i camera, kept outside the vendor
submodule.

`zed-ros2-wrapper` is a git submodule pinned to `v5.4.0`. Anything edited
inside it is reverted by `git submodule update`. This package holds one YAML
with every deliberate departure from Stereolabs' defaults, so the submodule
stays clean.

```
config/zed_overrides.yaml    every value we change, each with its reason
```

Any change you would otherwise make in `zed_wrapper/config/common_stereo.yaml`
or `zed2i.yaml` belongs here instead.

---

## Architecture

```
  zed-ros2-wrapper (submodule)                zed_custom_tuning (ours)
  ────────────────────────────                ────────────────────────
  common_stereo.yaml ─┐                       config/zed_overrides.yaml
  zed2i.yaml ─────────┤                                │
  object detection ───┤                                │ ros_params_override_path
                      ▼                                ▼
               zed_camera.launch.py  ◄─────  sensor_fusion/launch/bringup.launch.py
                      │
                      ▼
               /zed/zed_node  (images, depth, point cloud, odom, people)
```

| Direction | Package | Relation |
|---|---|---|
| Upstream | `zed_wrapper` (submodule) | Reads this file through its `ros_params_override_path` argument |
| Caller | [`sensor_fusion`](../../sensor_fusion/README.md) | `bringup.launch.py` passes the file to the wrapper |
| Downstream | `rtabmap`, Nav2 local costmap, collision monitor | Consume the depth, point cloud and image rates set here |
| Downstream | [`person_obstacles`](../person_obstacles/README.md) | Needs `od_enabled: true` from this file |

The package has no code. It only installs `config/`.

### Why only a YAML

The ZED wrapper accepts an override file, so we use upstream's launch file
unchanged and supply only the delta. Do not copy the wrapper's launch file
here: it is hundreds of lines of container and SVO plumbing that would need
hand-merging on every submodule bump.

The Hokuyo driver has no such hook, which is why
[`custom_config`](../../lidar/custom_config/README.md) owns a whole launch
file.

---

## Precedence

The wrapper stacks parameter sources in this order, later winning:

| # | Source | Owner |
|---|---|---|
| 1 | `common_stereo.yaml` | vendor |
| 2 | `zed2i.yaml` | vendor |
| 3 | object-detection YAMLs | vendor |
| 4 | **`config/zed_overrides.yaml`** | **this package** |
| 5 | the launch-argument dict | beats this file |
| 6 | inline `param_overrides:=k:=v` | highest |

Step 5 is the trap. These parameters are written from launch arguments
**after** this file, so setting them here silently does nothing:

```
pos_tracking.publish_tf        pos_tracking.publish_map_tf
sensors.publish_imu_tf         general.camera_model
general.camera_name            general.serial_number
general.camera_id              svo.svo_path
```

Set them as launch arguments in `sensor_fusion/launch/bringup.launch.py`.
`publish_tf: false` there is what keeps the EKF the sole owner of
`odom -> base_link`.

The file is keyed `/**:` so it applies whatever node name the wrapper ends up
with. Launch arguments such as `node_name` leak between sibling includes.

---

## What is overridden

The full reasoning sits beside each value in `config/zed_overrides.yaml`.

| Parameter | Vendor | Ours | Why |
|---|---|---|---|
| `general.grab_compute_capping_fps` | `0.0` (no cap) | `30.0` | Halves depth compute while the sensor still captures at 60 fps, so exposure stays short and turns stay sharp |
| `general.pub_frame_rate` | `0.0` (= grab rate, 60) | `30.0` | Stops publishing 60 image and depth pairs per second, while keeping the RGB-D pairing skew small |
| `depth.openni_depth_mode` | `false` (32FC1 m) | `true` (16UC1 mm) | Matches RTAB-Map's `Mem/SaveDepth16Format`, so depth is stored natively without a per-frame conversion |
| `depth.point_cloud_res` | `COMPACT` | `REDUCED` | The local costmap bins the cloud into 0.05 m cells; more resolution only costs GPU |
| `depth.point_cloud_freq` | `10.0` | `10.0` (pinned) | 2x the local costmap's 5 Hz update; pinned because the costmap depends on it |
| `depth.remove_saturated_areas` | `true` | `false` | Blanking overexposed pixels leaves stray depth at their edges, which marks false obstacles on sunlit floor and windows |
| `object_detection.od_enabled` | `false` | `true` | Feeds `person_obstacles`. The collision monitor stops the rover if detections stop |

**Keep `pub_frame_rate` equal to `grab_compute_capping_fps`.** Publishing
faster than the SDK processes buys nothing; processing faster than you
publish wastes compute. If CPU becomes the limit, lower both together.

The rate is set by pairing, not throughput: about 12% of depth frames have no
RGB frame at the same stamp, and the error from a mispaired frame is
`yaw_rate x publish period`.

The bottom of the YAML lists values **deliberately left at vendor defaults**
(`depth_mode`, `depth_confidence` / `depth_texture_conf`, `area_memory`,
`mapping_enabled`, `auto_exposure_time_range_max`) and why. Read those before
changing one.

Only values we change are listed. Copying a vendor default "for reference"
silently pins it against future upstream improvements.

---

## Build and run

```bash
cd ~/helios_ws
colcon build --packages-select zed_custom_tuning --symlink-install
source install/setup.bash
```

The normal bring-up already uses it:

```bash
ros2 launch sensor_fusion bringup.launch.py
```

Camera on its own, with the overrides:

```bash
ros2 launch zed_wrapper zed_camera.launch.py camera_model:=zed2i \
    ros_params_override_path:=$(ros2 pkg prefix --share zed_custom_tuning)/config/zed_overrides.yaml
```

---

## Verify

The wrapper logs `Using ROS parameters override file: <path>` at startup. That
only proves the path was passed. Read the values back from the live node:

```bash
ros2 param get /zed/zed_node general.grab_compute_capping_fps   # 30.0
ros2 param get /zed/zed_node general.pub_frame_rate             # 30.0
ros2 param get /zed/zed_node depth.openni_depth_mode            # true
ros2 param get /zed/zed_node object_detection.od_enabled        # true
```

Then the rates and encoding:

```bash
ros2 topic hz /zed/zed_node/rgb/color/rect/image   # ~30 Hz
ros2 topic hz /zed/zed_node/odom                   # ~30 Hz
ros2 topic hz /odometry/filtered                   # must stay ~30 Hz
ros2 topic echo /zed/zed_node/depth/depth_registered --field encoding --once   # 16UC1
```

Capping compute also caps `/zed/zed_node/odom`, because positional tracking
runs on processed grabs. The EKF runs at 30 Hz with `sensor_timeout: 0.2`, so
30 Hz clears it with one sample of margin. If `ekf_filter_node` logs
*failed to meet update rate*, raise `grab_compute_capping_fps` to `40.0` first.

---

## Related

| Package | Why |
|---|---|
| [`custom_covariance`](../custom_covariance/README.md) | Fixes the ZED's all-zero twist covariance before the EKF sees it |
| [`person_obstacles`](../person_obstacles/README.md) | Consumes the person detections enabled here |
| [`custom_config`](../../lidar/custom_config/README.md) | The same pattern for the Hokuyo |
| [`sensor_fusion`](../../sensor_fusion/README.md) | Passes this file to the wrapper; sets the launch-argument parameters |
