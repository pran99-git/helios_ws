"""Starts voice_bridge with its config. Needs voice_server and a /joy publisher."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Builds the launch description."""
    config = os.path.join(
        get_package_share_directory("voice_bridge"), "config", "voice_bridge.yaml"
    )
    return LaunchDescription(
        [
            Node(
                package="voice_bridge",
                executable="voice_bridge_node",
                parameters=[config],
                output="screen",
            )
        ]
    )
