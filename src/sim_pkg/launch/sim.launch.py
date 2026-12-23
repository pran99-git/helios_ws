"""The simulated rover: Gazebo world, sensors, drivetrain, and fused odometry.

Stands in for the first two terminals of launch_helios.md, the hardware
driver and the sensor bring-up, and stops at /odometry/filtered exactly as they
do. Everything above it (a mapper, Nav2, RL, exploration) runs unchanged;
start it with stack.launch.py.

What is simulated and what is the rover's own code:

    simulated (sim_pkg)                    real, unchanged
    -------------------------------------  ---------------------------------
    Gazebo world + Hokuyo + ZED sensors    twist_mux + estop_node
    sim_driver_node  (RoboClaw stand-in)   wheel_odometry_node
    vio_sim_node     (ZED VIO stand-in)    zed_odom_covariance_node
                                           robot_localization EKF

Every node runs on simulated time (/clock from Gazebo).

  ros2 launch sim_pkg sim.launch.py
  ros2 launch sim_pkg sim.launch.py gui:=false x:=5.0 y:=-2.0 yaw:=1.57
  ros2 launch sim_pkg sim.launch.py \
      world:=$(ros2 pkg prefix sim_pkg)/share/sim_pkg/worlds/small_house/small_house.world
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    Shutdown,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue

# base_link sits at wheel-axle height; spawning 1 mm above it settles the
# wheels onto the ground without a visible drop.
SPAWN_HEIGHT = 0.077  # m


def _gazebo(context: LaunchContext) -> list[ExecuteProcess]:
    """Starts Gazebo with or without its GUI.

    Runs `gz sim` directly rather than through ros_gz_sim's gz_sim.launch.py,
    which wraps it in `/bin/sh -c`: a shutdown signal then reaches only the
    shell, and the simulator is orphaned with its /clock still running, which
    corrupts the next run's time.

    Args:
        context: Launch context, for resolving the world and gui arguments.

    Returns:
        The simulator process. Closing it ends the whole launch.
    """
    world = LaunchConfiguration("world").perform(context)
    gui = LaunchConfiguration("gui").perform(context).lower() == "true"
    # -r starts unpaused. Without the GUI the server still renders the
    # cameras and the GPU lidar, which --headless-rendering allows with no
    # display attached.
    mode = [] if gui else ["-s", "--headless-rendering"]
    return [
        ExecuteProcess(
            cmd=["gz", "sim", "-r", "-v", "2", *mode, world],
            output="screen",
            on_exit=[Shutdown(reason="Gazebo exited")],
        )
    ]


def generate_launch_description() -> LaunchDescription:
    """Builds the simulated hardware and perception layers.

    Returns:
        Gazebo, the robot, the bridge, and the rover's own fusion nodes.
    """
    sim = get_package_share_directory("sim_pkg")
    low_level = get_package_share_directory("low_level_control_pkg")
    wheel = get_package_share_directory("wheel_odometry")
    covariance = get_package_share_directory("custom_covariance")
    fusion = get_package_share_directory("sensor_fusion")
    description = get_package_share_directory("helios_description")

    robot_description = ParameterValue(
        Command(["xacro ", os.path.join(sim, "urdf", "helios_sim.urdf.xacro")]),
        value_type=str,
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world",
                default_value=os.path.join(sim, "worlds", "helios_lab.sdf"),
                description="SDF world file",
            ),
            DeclareLaunchArgument(
                "gui", default_value="true", description="Show the Gazebo GUI"
            ),
            DeclareLaunchArgument("x", default_value="0.0", description="Spawn x, m"),
            DeclareLaunchArgument("y", default_value="0.0", description="Spawn y, m"),
            DeclareLaunchArgument(
                "yaw", default_value="0.0", description="Spawn heading, rad"
            ),
            DeclareLaunchArgument(
                "people",
                default_value="false",
                description="Collision monitor keeps out of /people/keep_out; needs a person source, which the sim lacks",
            ),
            # Applies to every node below, the included launch files' too.
            SetParameter(name="use_sim_time", value=True),
            # The URDF's package://helios_description meshes resolve against
            # this path; without it Gazebo draws the robot without visuals.
            AppendEnvironmentVariable(
                "GZ_SIM_RESOURCE_PATH", os.path.dirname(description)
            ),
            # model:// URIs of the small house world.
            AppendEnvironmentVariable(
                "GZ_SIM_RESOURCE_PATH",
                os.path.join(sim, "worlds", "small_house", "models"),
            ),
            OpaqueFunction(function=_gazebo),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": robot_description}],
            ),
            # Zero wheel angles, as on the rover: nothing downstream reads them.
            Node(
                package="joint_state_publisher",
                executable="joint_state_publisher",
                output="screen",
            ),
            Node(
                package="ros_gz_sim",
                executable="create",
                output="screen",
                arguments=[
                    "-topic",
                    "robot_description",
                    "-name",
                    "helios",
                    "-x",
                    LaunchConfiguration("x"),
                    "-y",
                    LaunchConfiguration("y"),
                    "-z",
                    str(SPAWN_HEIGHT),
                    "-Y",
                    LaunchConfiguration("yaw"),
                ],
            ),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="gz_bridge",
                output="screen",
                parameters=[
                    {"config_file": os.path.join(sim, "config", "bridge.yaml")}
                ],
            ),
            # twist_mux, the e-stop and the collision monitor, without the
            # serial driver. Under a full stack Gazebo renders the depth camera
            # only every ~2 s of sim time, and the rover's 1 s source timeout
            # would then hold the simulated rover still.
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(low_level, "launch", "roboclaw_driver.launch.py")
                ),
                launch_arguments={
                    "driver": "false",
                    "people": LaunchConfiguration("people"),
                    "source_timeout": "3.0",
                }.items(),
            ),
            # The RoboClaw stand-in reads the rover's own roboclaw.yaml first,
            # then the simulation-only values.
            Node(
                package="sim_pkg",
                executable="sim_driver_node",
                name="roboclaw_driver",
                output="screen",
                parameters=[
                    os.path.join(low_level, "config", "roboclaw.yaml"),
                    os.path.join(sim, "config", "sim_driver.yaml"),
                ],
            ),
            Node(
                package="wheel_odometry",
                executable="wheel_odometry_node",
                name="wheel_odometry",
                # An explicit namespace fully specifies the node name, so launch keys the
                # overrides below to this node. As a wildcard they lose to the YAML's
                # node-specific entry whenever a global parameter (use_sim_time) is set.
                namespace="",
                output="screen",
                parameters=[
                    os.path.join(wheel, "config", "wheel_odometry.yaml"),
                    {"publish_tf": False},
                ],
            ),
            Node(
                package="sim_pkg",
                executable="vio_sim_node",
                name="zed_vio_sim",
                output="screen",
                parameters=[os.path.join(sim, "config", "vio_sim.yaml")],
            ),
            Node(
                package="custom_covariance",
                executable="zed_odom_covariance_node",
                name="zed_odom_covariance",
                output="screen",
                parameters=[
                    os.path.join(covariance, "config", "zed_odom_covariance.yaml")
                ],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(fusion, "launch", "ekf.launch.py")
                ),
            ),
        ]
    )
