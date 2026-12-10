"""Starts the RL -> Nav2 -> stop supervisor with its config."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Builds the launch description.

    Returns:
        The rl_supervisor node, parameterised from config/rl_supervisor.yaml.
    """
    config = os.path.join(
        get_package_share_directory("rl_supervisor"), "config", "rl_supervisor.yaml"
    )
    return LaunchDescription(
        [
            Node(
                package="rl_supervisor",
                executable="rl_supervisor_node",
                name="rl_supervisor",
                output="screen",
                parameters=[config],
            )
        ]
    )
