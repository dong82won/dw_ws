"""Launch Gazebo Harmonic with the V-mark docking test world."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_share = get_package_share_directory("tb3_gazebo")
    ros_gz_sim_share = get_package_share_directory("ros_gz_sim")

    world = LaunchConfiguration("world")
    gz_args = LaunchConfiguration("gz_args")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world",
                default_value=os.path.join(pkg_share, "worlds", "v_mark_world.sdf"),
                description="Path to the Gazebo world file",
            ),
            DeclareLaunchArgument(
                "gz_args",
                default_value="",
                description="Extra arguments passed to gz sim (e.g. -s for headless server only)",
            ),
            # Makes model://v_mark resolve to <share>/tb3_gazebo/models/v_mark
            AppendEnvironmentVariable(
                "GZ_SIM_RESOURCE_PATH",
                os.path.join(pkg_share, "models"),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(ros_gz_sim_share, "launch", "gz_sim.launch.py")
                ),
                launch_arguments={
                    "gz_args": [world, " -r ", gz_args],
                }.items(),
            ),
        ]
    )
