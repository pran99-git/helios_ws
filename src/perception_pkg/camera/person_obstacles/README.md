# person_obstacles

Turns the people the ZED 2i detects into obstacles, so the rover goes around a
person with room to spare, or stops and waits when there is no room.

It never replaces the laser or the depth cloud. It adds a personal-space
margin on top of the body those sensors already see. It reads the wrapper's
`zed_msgs/ObjectsStamped` and publishes only standard `sensor_msgs/PointCloud2`.

---

## Architecture

```
 ZED 2i ──► zed_node (od_enabled) ──► /zed/zed_node/obj_det/objects
                                              │
                                              ▼
                                       person_obstacles
                    ┌─────────────────────────┼──────────────────────────┐
                    ▼                         ▼                          ▼
        /people/personal_space        /people/clearing           /people/keep_out
        disk r = 0.45 m per person    ring r = 6 m round rover   disk r = 0.35 m per person
                    │                         │                          │
                    └──► people_layer ◄───────┘                          ▼
                         (local + global costmap)               collision_monitor
                              │                                 (low_level_control_pkg)
                              ▼                                          │
                    planner routes round, or no route: wait     autonomy never drives
                                                                the footprint into it
```

| Direction | Package | Relation |
|---|---|---|
| Upstream | `zed_wrapper` (submodule) | Publishes the detections; object detection is enabled in [`zed_custom_tuning`](../zed_custom_tuning/README.md) |
| Downstream | [`navigation_pkg`](../../../navigation_pkg/README.md) | `people_layer` in both costmaps reads personal space and clearing |
| Downstream | [`low_level_control_pkg`](../../../low_level_control_pkg/README.md) | `collision_monitor` reads keep-out as its `people` source |
| Caller | `sensor_fusion/launch/bringup.launch.py` | Starts this node whenever `camera:=true` |

| Consumer | Effect |
|---|---|
| Nav2 costmaps | Routes keep the footprint 0.45 m from a person's centre. No route means no motion |
| `collision_monitor` | Slows and stops any autonomous command (RL or Nav2) before the footprint reaches 0.35 m of a person. The joystick is not checked |

The RL policy reads a scan, not the costmap, so the collision monitor is what
keeps it off people.

---

## How it works

For every detection message, empty or not:

1. Keep detections labelled `PERSON` (case ignored), confidence at least 50,
   within 5 m, with a finite position and a tracker state other than
   `TERMINATE`. `SEARCHING` still counts: the SDK predicts a briefly occluded
   person, which is the safe choice.
2. Transform each centre from the camera frame to `base_link` at the image's
   timestamp.
3. Fill a disk around each centre with points at most 4 cm apart (below the
   5 cm costmap cell), at 0.12 m above `base_link`.
4. Publish the three clouds with the image's timestamp.

**Why a separate costmap layer.** Costmap marks persist until a ray clears
them. `people_layer` is its own `ObstacleLayer`: every cycle the clearing
ring sweeps all cells within 6 m, then current disks are marked again. People
who left are forgotten at once; real obstacles in `obstacle_layer` are
untouched.

**Why it publishes when nobody is there.** An empty cloud means "no people".
No cloud at all means detection stopped, and the collision monitor's source
timeout then stops autonomy. A missing transform publishes nothing for the
same reason.

| Situation | Result |
|---|---|
| Person ahead, room to pass | Planner routes around the 0.45 m disk |
| Person ahead, gap too narrow | No route; rover waits until they move |
| RL or Nav2 drives straight at a person | Collision monitor ramps down and stops short of the 0.35 m disk |
| Operator drives at a person | **Nothing stops it**: the joystick bypasses the monitor |
| Person walks up to a stopped rover | Keep-out overlaps the footprint: autonomy frozen until they step back; the joystick still drives |
| Detection stops (ZED down, detection off) | Collision monitor stops autonomy |

---

## Files

| File | Role |
|---|---|
| `person_obstacles/people.py` | Selection and point generation. No ROS imports |
| `person_obstacles/person_obstacles_node.py` | Thin node: message conversion, TF, publishing |
| `config/person_obstacles.yaml` | Radii, thresholds, topics; every value commented with units |
| `launch/person_obstacles.launch.py` | Runs the node alone |
| `test/test_people.py` | Selection rules, disk coverage, clearing ring spacing |

### Parameters

| Parameter | Value | Unit | Meaning |
|---|---|---|---|
| `person_label` | `PERSON` | | Class name, case ignored |
| `min_confidence` | 50.0 | 0 to 100 | Lowest detection confidence kept |
| `max_range` | 5.0 | m | Must stay inside `clearing_radius` or a disk is never erased |
| `personal_space_radius` | 0.45 | m | Planner's margin around a person's centre |
| `keep_out_radius` | 0.35 | m | Collision monitor's margin; keep at least 0.06 m under personal space |
| `point_spacing` | 0.04 | m | Below the 0.05 m costmap cell |
| `clearing_radius` | 6.0 | m | Ring that clears `people_layer` each cycle |
| `point_height` | 0.12 | m | Above `base_link`, inside every consumer's height band |
| `tf_timeout` | 0.1 | s | Wait for the camera to `base_link` transform |

---

## Build and run

```bash
cd ~/helios_ws
colcon build --packages-select person_obstacles --symlink-install
source install/setup.bash
ros2 launch person_obstacles person_obstacles.launch.py   # alone; bringup normally starts it
```

Tests:

```bash
colcon test --packages-select person_obstacles && colcon test-result --verbose
```

Verify:

```bash
ros2 topic hz /zed/zed_node/obj_det/objects       # detector running, ~29 Hz
ros2 topic hz /people/keep_out                    # same rate: the node keeps up
ros2 topic echo /people/keep_out --field width    # 0 with nobody in view
```

---

## Cost and limits

Measured on the rover with one person in view:

| Measure | Value |
|---|---|
| `zed_container` CPU with detection on | about 106 % |
| GPU load (`GR3D_FREQ`) | about 53 % |
| First start | about 5 min optimising the detection model, once |

| Known gap | Why |
|---|---|
| People behind the rover | The ZED faces forward; the laser still sees their legs as plain obstacles |
| Detection misses | A missed person is still a laser and depth obstacle, just without the margin |
| Moving people | The disk is centred on the current position; velocity is not used |
| Simulation | `sim_pkg` has no detector; see its README for running with a person source |
