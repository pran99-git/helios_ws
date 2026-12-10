"""RoboClaw hardware driver -- owner of both RoboClaw serial ports.

Publishes raw per-wheel encoder counts (roboclaw/wheel_encoders,
sensor_msgs/JointState) for perception_pkg's wheel_odometry_node to consume,
and subscribes to /cmd_vel (true m/s and rad/s) for closed-loop speed control.

Also starts twist_mux and the collision monitor. Everything that wants to
drive goes through twist_mux by priority, and its winner goes through the
collision monitor before it reaches the driver:

    /cmd_vel_estop      estop_node, zeroed        priority 250
    /cmd_vel_joy        teleop_joy_node           priority 100
    /cmd_vel_rl         rl_bridge                 priority  30
    /cmd_vel_smoothed   Nav2's velocity_smoother  priority  10
    /cmd_vel_lock       estop_node, latched lock  lock     200
                               │
                     twist_mux ──► /cmd_vel_mux ──► collision_monitor ──► /cmd_vel

The collision monitor slows any command that would bring the footprint within
1.2 s of an obstacle seen by the laser or the ZED cloud, whoever sent it, and
stops the rover if either sensor goes silent. So with this layer on, the
rover only moves while the sensors (terminal 2) are running.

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

collision_monitor:=false restores the direct twist_mux -> /cmd_vel path, for
bench work with the wheels off the ground and no sensors running. Never drive
on the floor with it off.

driver:=false starts twist_mux and the e-stop without the serial driver. That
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


def generate_launch_description() -> LaunchDescription:
    """Builds the RoboClaw driver launch description.

    Returns:
        The driver node, parameterised from config/roboclaw.yaml, plus
        twist_mux, the e-stop and the collision monitor.
    """
    pkg = get_package_share_directory("low_level_control_pkg")
    config = os.path.join(pkg, "config", "roboclaw.yaml")
    mux_config = os.path.join(pkg, "config", "twist_mux.yaml")
    estop_config = os.path.join(pkg, "config", "estop.yaml")
    monitor_config = os.path.join(pkg, "config", "collision_monitor.yaml")
    monitor_on = IfCondition(LaunchConfiguration("collision_monitor"))
    # With the monitor on, twist_mux feeds it instead of the driver.
    mux_out = PythonExpression(
        [
            "'cmd_vel_mux' if '",
            LaunchConfiguration("collision_monitor"),
            "'.lower() == 'true' else 'cmd_vel'",
        ]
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
                description="Pass every command through the collision monitor; false only for bench work",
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
                remappings=[("cmd_vel_out", mux_out)],
            ),
            Node(
                package="nav2_collision_monitor",
                executable="collision_monitor",
                name="collision_monitor",
                output="screen",
                parameters=[monitor_config],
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
