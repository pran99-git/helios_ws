# person_obstacles

Turns the people the ZED 2i detects into obstacles, so the rover goes around a
person with room to spare, or stops and waits when there is no room. It never
replaces the laser or the depth cloud: it adds a personal-space margin on top
of the body those sensors already see.

It sits next to `zed-ros2-wrapper` but **is our code, not the vendor's**. It
reads the wrapper's own `zed_msgs/ObjectsStamped`, and publishes only standard
`sensor_msgs/PointCloud2`.

---

## Where it sits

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
                    planner routes round, or no route: wait     footprint never enters,
                                                                RL or Nav2 driving
```

| Consumer | Uses | Effect |
|---|---|---|
| Nav2 costmaps, `people_layer` | personal space + clearing | Routes keep the footprint 0.45 m from a person's centre. No route means no motion |
| `collision_monitor` | keep-out | Slows and stops any autonomous command before the footprint reaches 0.35 m of a person. The joystick is not checked |

The RL policy reads only the laser, so the collision monitor is what keeps it
off people. Nav2 sees both.

---

## How it works

For every detection message, empty or not:

1. Keep detections labelled `PERSON` (case ignored) with confidence of at least 50 and within
   5 m, so every disk stays inside the clearing ring. A tracker state of `SEARCHING` still counts: the SDK predicts a briefly
   occluded person for 2 s, which is the safe choice.
2. Transform each centre from the camera frame to `base_link`, at the image's
   timestamp.
3. Fill a disk around each centre with points no more than 4 cm apart, below
   the 5 cm costmap cell, at 0.12 m above `base_link`.
4. Publish the three clouds with the image's timestamp.

**Why a separate costmap layer.** Marks in a costmap persist until a ray clears
them, and nothing would clear a disk once its person walked away. `people_layer`
is its own `ObstacleLayer`: every cycle the clearing ring's rays sweep every
cell within 6 m, then the current disks are marked again. Real obstacles live
in `obstacle_layer` and are untouched by that sweep.

**Why it publishes when nobody is there.** An empty cloud means "no people".
No cloud at all means detection stopped, and the collision monitor's source
timeout then stops autonomy. A missing transform also publishes nothing, for
the same reason.

| Situation | Result |
|---|---|
| Person ahead, room to pass | Planner routes around the 0.45 m disk |
| Person ahead, gap too narrow | No route; rover waits until they move |
| RL or Nav2 drives straight at a person | Collision monitor ramps down and stops 0.35 m + footprint margin away |
| The operator drives at a person | **Nothing stops it**: the joystick bypasses the monitor |
| Person walks up to a stopped rover | Keep-out overlaps the footprint: autonomy frozen in every direction until they step back; the joystick still drives |
| Detection stops (ZED down, OD off) | Collision monitor stops autonomy |

---

## Files

| File | Role |
|---|---|
| `person_obstacles/people.py` | Selection and point generation. No ROS imports |
| `person_obstacles/person_obstacles_node.py` | Thin node: message conversion, TF, publishing |
| `config/person_obstacles.yaml` | Radii, thresholds, topics; every value commented with units |
| `launch/person_obstacles.launch.py` | Runs the node alone |
| `test/test_people.py` | Selection rules, disk coverage, clearing ring spacing |

`sensor_fusion/launch/bringup.launch.py` starts it with the camera (terminal 2).
Object detection is switched on in `zed_custom_tuning/config/zed_overrides.yaml`.

---

## Build and run

```bash
colcon build --packages-select person_obstacles --symlink-install
ros2 launch person_obstacles person_obstacles.launch.py   # alone; bringup normally starts it
```

```bash
ros2 topic hz /zed/zed_node/obj_det/objects   # detector running
ros2 topic hz /people/keep_out                # same rate: the adapter keeps up
ros2 topic echo /people/keep_out --field width   # 0 with nobody in view
```

---

## Verified

In `sim_pkg` with a fake detector placing a person 1.8 m ahead:

| Check | Result |
|---|---|
| Local costmap at the person | Lethal (100) |
| RL input driving at them at 0.3 m/s | Stopped 0.71 m from their centre |
| Reversing away | Not limited |
| Person leaves | Cell cleared to 0 within one cycle |
| Detector goes silent | Nothing reaches `/cmd_vel` |
| Planning to a goal beyond them | Path found, passing 1.01 m from their centre |

On the rover, with the real ZED and one person about 0.95 m from the camera:

| Check | Result |
|---|---|
| `/zed/zed_node/obj_det/objects` | 29 Hz |
| `/people/keep_out` | 31 Hz, one 492-point disk |
| `zed_container` CPU with detection on | about 106 % |
| GPU load (`GR3D_FREQ`) | about 53 % |
| First start | about 5 min optimising the detection model, once |

The wrapper labels people `PERSON` in upper case and sends some objects with
NaN positions; both are handled, and the first was caught only by this live
test.

| Known gap | Why |
|---|---|
| People behind the rover | The ZED faces forward; the laser still sees their legs as plain obstacles |
| Detection misses | A missed person is still a laser and depth obstacle, just without the margin |
| Moving people | The disk is centred on the current position; velocity is not used yet |

---

## Related

- [`low_level_control_pkg`](../../../low_level_control_pkg/README.md): the collision monitor
- [`navigation_pkg`](../../../navigation_pkg/README.md): the costmaps and `people_layer`
- [`zed_custom_tuning`](../zed_custom_tuning/README.md): where object detection is enabled
