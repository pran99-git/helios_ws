"""Cosmos3-Edge goal reasoning for Helios: a text target in, a map goal out.

Runs on top of a stack that is already up:

    1. sensor_fusion bringup.launch.py   (ZED RGB + depth, odom -> base_link)
    2. a mapper or AMCL                  (map -> odom)
    3. cosmos_server, started separately: `docker compose up -d` in
       src/cosmos_pkg/cosmos_server (about 2.5 min to load)

The server is not started here: it takes minutes to load and holds GPU memory,
so it outlives any one launch.

Publishes goals on /mission/goal_pose, which rl_supervisor routes to a controller.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    params = os.path.join(
        get_package_share_directory("cosmos_bridge"), "config", "cosmos_bridge.yaml"
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("params_file", default_value=params),
            DeclareLaunchArgument(
                "memory_file",
                default_value="",
                description="Object memory file; empty turns it off.",
            ),
            DeclareLaunchArgument(
                "localization_pose_topic",
                default_value="/amcl_pose",
                description="Pose that gates memory: /amcl_pose, or /pose from slam_toolbox.",
            ),
            Node(
                package="cosmos_bridge",
                executable="cosmos_bridge_node",
                name="cosmos_bridge",
                parameters=[
                    LaunchConfiguration("params_file"),
                    {
                        "memory_file": LaunchConfiguration("memory_file"),
                        "localization_pose_topic": LaunchConfiguration(
                            "localization_pose_topic"
                        ),
                    },
                ],
                output="screen",
            ),
        ]
    )
