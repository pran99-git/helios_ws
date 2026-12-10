"""Starts the person obstacle adapter with its config."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Builds the launch description.

    Returns:
        The person_obstacles node, parameterised from config/person_obstacles.yaml.
    """
    config = os.path.join(
        get_package_share_directory("person_obstacles"),
        "config",
        "person_obstacles.yaml",
    )
    return LaunchDescription(
        [
            Node(
                package="person_obstacles",
                executable="person_obstacles_node",
                name="person_obstacles",
                output="screen",
                parameters=[config],
            )
        ]
    )
