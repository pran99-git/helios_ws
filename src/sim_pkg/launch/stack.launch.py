"""The rover's own upper layers, run against the simulator on simulated time.

Includes the real launch files unchanged: a mapper, Nav2, and optionally the
VLA policy, the RL policy and frontier exploration. Start sim.launch.py first.

    layer          argument          real launch file it includes
    -------------  ----------------  --------------------------------------
    mapper         mapper:=...       slam_toolbox | amcl_localization | rtabmap
    navigation     nav:=true         navigation_pkg navigation.launch.py
    VLA policy     vla:=true         vla_bridge vla_navigation.launch.py
    RL policy      rl:=true          rl_bridge rl_bridge.launch.py
    exploration    explore:=true     mapping_localization_pkg exploration.launch.py
    joystick       joy:=true         low_level_control_pkg joy_teleop.launch.py

Combinations the stack cannot run are refused at launch, not discovered on
the floor: RL and VLA both drive and must not run together, and exploration
needs a map that grows. The policies and exploration also need Nav2's
planner, but that may be running from another instance of this file, so it is
not checked here; they wait for planner_server on their own.

  ros2 launch sim_pkg stack.launch.py rviz:=true                  # map + Nav2
  ros2 launch sim_pkg stack.launch.py vla:=true                   # + VLA
  ros2 launch sim_pkg stack.launch.py rl:=true mapper:=amcl         # known map
  ros2 launch sim_pkg stack.launch.py explore:=true               # Nav2 explores

Run it more than once to add layers in separate terminals, with mapper:=none
nav:=false on every instance after the first.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetParameter

DEFAULT_POLICY = os.path.expanduser(
    "~/helios_ws/src/rl_pkg/rl_sim/policies/tracker_v3.onnx"
)
MAPPERS = ("slam_toolbox", "amcl", "rtabmap", "none")


def _include(package: str, path: str, args: dict[str, str]) -> IncludeLaunchDescription:
    """Includes one of the rover's launch files with the given arguments.

    Args:
        package: Package that owns the launch file.
        path: Launch file path inside the package's share directory.
        args: Launch arguments to pass through.

    Returns:
        The include action.
    """
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(package), path)
        ),
        launch_arguments=args.items(),
    )


def _flag(context: LaunchContext, name: str) -> bool:
    """Reads a boolean launch argument."""
    return LaunchConfiguration(name).perform(context).lower() == "true"


def _layers(context: LaunchContext) -> list[IncludeLaunchDescription]:
    """Validates the requested combination and includes each layer.

    Args:
        context: Launch context, for resolving the arguments.

    Returns:
        One include per requested layer.

    Raises:
        RuntimeError: If the combination cannot run.
    """
    mapper = LaunchConfiguration("mapper").perform(context)
    map_yaml = LaunchConfiguration("map").perform(context)
    nav, vla, rl = _flag(context, "nav"), _flag(context, "vla"), _flag(context, "rl")
    explore, joy, rviz = (
        _flag(context, "explore"),
        _flag(context, "joy"),
        _flag(context, "rviz"),
    )

    if mapper not in MAPPERS:
        raise RuntimeError(f"mapper must be one of {MAPPERS}, got '{mapper}'")
    if vla and rl:
        raise RuntimeError(
            "vla:=true and rl:=true both drive the rover; RL outranks the VLA in "
            "twist_mux and would silently override it. Run one at a time."
        )
    if explore and mapper not in ("slam_toolbox", "none"):
        raise RuntimeError(
            "explore:=true needs a map that grows: mapper:=slam_toolbox "
            "(or none, if slam_toolbox already runs in another terminal)"
        )
    if explore and rl:
        raise RuntimeError("exploration drives through Nav2 or the VLA, not RL")

    # One RViz: the navigation layout when Nav2 runs, else the mapper's own.
    rviz_mapper = "true" if rviz and not nav else "false"
    layers = []

    if mapper == "slam_toolbox":
        layers.append(
            _include(
                "mapping_localization_pkg",
                "slam_toolbox/launch/slam_toolbox.launch.py",
                {"rviz": rviz_mapper},
            )
        )
    elif mapper == "amcl":
        layers.append(
            _include(
                "mapping_localization_pkg",
                "localization/launch/amcl_localization.launch.py",
                {"map": map_yaml, "rviz": rviz_mapper},
            )
        )
    elif mapper == "rtabmap":
        # Owning map -> odom is opt-in for rtabmap; as the only mapper it must.
        layers.append(
            _include(
                "mapping_localization_pkg",
                "rtabmap/launch/rtabmap.launch.py",
                {"publish_tf_map": "true", "rviz": rviz_mapper},
            )
        )

    if nav:
        layers.append(
            _include(
                "navigation_pkg",
                "launch/navigation.launch.py",
                {"rviz": "true" if rviz else "false"},
            )
        )
    if vla:
        layers.append(
            _include(
                "vla_bridge",
                "launch/vla_navigation.launch.py",
                {"walker": LaunchConfiguration("walker").perform(context)},
            )
        )
    if rl:
        layers.append(
            _include(
                "rl_bridge",
                "launch/rl_bridge.launch.py",
                {
                    "policy": LaunchConfiguration("policy").perform(context),
                    "speed_scale": LaunchConfiguration("speed_scale").perform(context),
                },
            )
        )
    if explore:
        # Exploration's own default sends goals to the VLA walker; without the
        # VLA they go to Nav2's bt_navigator instead.
        goal_topic = "/vla/route_goal" if vla else "/goal_pose"
        layers.append(
            _include(
                "mapping_localization_pkg",
                "exploration/launch/exploration.launch.py",
                {"goal_topic": goal_topic},
            )
        )
    if joy:
        layers.append(
            _include("low_level_control_pkg", "launch/joy_teleop.launch.py", {})
        )
    return layers


def generate_launch_description() -> LaunchDescription:
    """Builds the upper layers on simulated time.

    Returns:
        The argument declarations and the requested layers.
    """
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "mapper",
                default_value="slam_toolbox",
                description="slam_toolbox | amcl | rtabmap | none",
            ),
            # The exact map of the default world (world_to_map), so a
            # known-map test does not inherit a SLAM run's errors.
            DeclareLaunchArgument(
                "map",
                default_value=os.path.join(
                    get_package_share_directory("sim_pkg"), "maps", "helios_lab.yaml"
                ),
                description="Map .yaml for mapper:=amcl",
            ),
            DeclareLaunchArgument(
                "nav", default_value="true", description="Start Nav2"
            ),
            DeclareLaunchArgument(
                "vla", default_value="false", description="Start the VLA policy"
            ),
            DeclareLaunchArgument(
                "walker",
                default_value="true",
                description="VLA subgoal walker; pose goals then go to /vla/route_goal",
            ),
            DeclareLaunchArgument(
                "rl", default_value="false", description="Start the RL policy"
            ),
            DeclareLaunchArgument(
                "policy", default_value=DEFAULT_POLICY, description="RL policy .onnx"
            ),
            DeclareLaunchArgument(
                "speed_scale",
                default_value="0.6",
                description="RL output leash, 1.0 = 0.40 m/s",
            ),
            DeclareLaunchArgument(
                "explore",
                default_value="false",
                description="Frontier exploration; goals to the VLA if vla:=true, else Nav2",
            ),
            DeclareLaunchArgument(
                "joy",
                default_value="false",
                description="Gamepad teleop (needs a gamepad on this machine)",
            ),
            DeclareLaunchArgument(
                "rviz", default_value="false", description="Start RViz"
            ),
            # Applies to every node in every included launch file.
            SetParameter(name="use_sim_time", value=True),
            OpaqueFunction(function=_layers),
        ]
    )
