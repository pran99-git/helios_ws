"""RoboClaw hardware driver -- owner of both RoboClaw serial ports.

Publishes raw per-wheel encoder counts (roboclaw/wheel_encoders,
sensor_msgs/JointState) for perception_pkg's wheel_odometry_node to consume,
and subscribes to /cmd_vel (true m/s and rad/s) for closed-loop speed control.

Also starts two priority multiplexers and the collision monitor. Autonomy is
merged first and checked; the joystick and the e-stop join after the check:

    /cmd_vel_rl         rl_bridge                 priority  30
    /cmd_vel_smoothed   Nav2's velocity_smoother  priority  10
                               │
      autonomy_mux ──► /cmd_vel_mux ──► collision_monitor ──► /cmd_vel_safe

    /cmd_vel_estop      estop_node, zeroed        priority 250
    /cmd_vel_lock       estop_node, latched lock  lock     200
    /cmd_vel_joy        teleop_joy_node           priority 100
    /cmd_vel_safe       autonomy, checked         priority  10
                               │
                     twist_mux ──► /cmd_vel

The collision monitor slows any autonomous command that would bring the
footprint within 1.2 s of an obstacle seen by the laser or the ZED cloud, or
into a detected person's keep-out disk. It stops autonomy if any of those
sources goes silent, so autonomy only drives while the sensors and person
detection (terminal 2) are running. The joystick is not checked: the operator
must be able to drive the rover out of a tight spot.

The joystick outranks autonomy, so grabbing it overrides Nav2 without having
to shut the nav stack down. It lives here rather than in a launch file of its
own because the driver must never be up without it: with the mux missing,
nothing publishes /cmd_vel and the rover simply will not move.

Requires: sudo apt install ros-jazzy-twist-mux

Run this exactly once, whenever the rover is powered and connected -- it's
the low-level-control subsystem's hardware-I/O boundary. Everything else
that needs the RoboClaws (wheel odometry, teleop, path-planner
control node) talks to it over ROS topics, not the serial port directly.

  ros2 launch low_level_control_pkg roboclaw_driver.launch.py

collision_monitor:=false sends autonomy to twist_mux unchecked, for bench
work with the wheels off the ground and no sensors running. Never drive
on the floor with it off.

source_timeout:=3.0 lets each sensor be silent longer before the monitor
stops the rover. Only for simulation, where Gazebo under load renders the
depth camera every ~2 s of sim time. The rover keeps the YAML's 1 s.

people:=false drops the person keep-out source, for simulation, which has no
person detection. On the rover a silent detector stops autonomy instead.

driver:=false starts the muxes and the e-stop without the serial driver. That
is how sim_pkg runs this layer: its simulated driver stands in for the
RoboClaws, and the mux and e-stop above it stay the rover's own.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """Builds the RoboClaw driver launch description.

    Returns:
        The driver node, parameterised from config/roboclaw.yaml, plus
        both muxes, the e-stop and the collision monitor.
    """
    pkg = get_package_share_directory("low_level_control_pkg")
    config = os.path.join(pkg, "config", "roboclaw.yaml")
    mux_config = os.path.join(pkg, "config", "twist_mux.yaml")
    estop_config = os.path.join(pkg, "config", "estop.yaml")
    monitor_config = os.path.join(pkg, "config", "collision_monitor.yaml")
    monitor_on = IfCondition(LaunchConfiguration("collision_monitor"))
    # With the monitor on, autonomy_mux feeds it instead of twist_mux.
    autonomy_out = PythonExpression(
        [
            "'cmd_vel_mux' if '",
            LaunchConfiguration("collision_monitor"),
            "'.lower() == 'true' else 'cmd_vel_safe'",
        ]
    )

    sources = ParameterValue(
        PythonExpression(
            [
                "['scan', 'zed_cloud', 'costmap', 'people'] if '",
                LaunchConfiguration("people"),
                "'.lower() == 'true' else ['scan', 'zed_cloud', 'costmap']",
            ]
        ),
        value_type=list[str],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "driver",
                default_value="true",
                description="Start the RoboClaw serial driver; false for simulation",
            ),
            DeclareLaunchArgument(
                "collision_monitor",
                default_value="true",
                description="Pass autonomous commands through the collision monitor; false only for bench work",
            ),
            DeclareLaunchArgument(
                "source_timeout",
                default_value="1.0",
                description="Seconds a sensor may be silent before autonomy is stopped; raise only in simulation",
            ),
            DeclareLaunchArgument(
                "people",
                default_value="true",
                description="Keep the footprint out of detected people's space; false only in simulation",
            ),
            Node(
                package="low_level_control_pkg",
                executable="roboclaw_driver_node",
                name="roboclaw_driver",
                output="screen",
                parameters=[config],
                condition=IfCondition(LaunchConfiguration("driver")),
            ),
            Node(
                package="twist_mux",
                executable="twist_mux",
                name="twist_mux",
                output="screen",
                parameters=[mux_config],
                remappings=[("cmd_vel_out", "cmd_vel")],
            ),
            Node(
                package="twist_mux",
                executable="twist_mux",
                name="autonomy_mux",
                output="screen",
                parameters=[mux_config],
                remappings=[("cmd_vel_out", autonomy_out)],
            ),
            Node(
                package="nav2_collision_monitor",
                executable="collision_monitor",
                name="collision_monitor",
                # With a namespace given, the dict below is written for this node
                # by name. Without one it is written under /**, and the YAML's
                # node-specific values silently win over it.
                namespace="",
                output="screen",
                parameters=[
                    monitor_config,
                    {
                        "observation_sources": sources,
                        "source_timeout": ParameterValue(
                            LaunchConfiguration("source_timeout"), value_type=float
                        ),
                    },
                ],
                condition=monitor_on,
            ),
            # Feeds the monitor the local costmap's obstacles. Without Nav2 the
            # source stays silent and the monitor holds autonomy stopped.
            Node(
                package="low_level_control_pkg",
                executable="costmap_obstacles_node",
                name="costmap_obstacles",
                output="screen",
                condition=monitor_on,
            ),
            # collision_monitor is a lifecycle node: it does nothing until
            # configured and activated, which this manager does at startup.
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_collision_monitor",
                output="screen",
                parameters=[
                    {
                        "autostart": True,
                        "node_names": ["collision_monitor"],
                        "bond_timeout": 4.0,
                    }
                ],
                condition=monitor_on,
            ),
            Node(
                package="low_level_control_pkg",
                executable="estop_node",
                name="estop",
                output="screen",
                parameters=[estop_config],
            ),
        ]
    )
