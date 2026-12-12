import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config_dir = os.path.join(
        get_package_share_directory("custom_teleop_pkg"), "config", "teleop_params.yaml"
    )

    return LaunchDescription(
        [
            Node(
                package="joy",
                executable="joy_node",
                name="joy_node",
                parameters=[
                    {
                        "dev": "/dev/input/js_tb3",
                        "deadzone": 0.05,
                        "autorepeat_rate": 20.0
                    }
                ],
            ),
            Node(
                package="custom_teleop_pkg",
                executable="custom_teleop_node",
                name="custom_joy_teleop",
                output="screen",
                parameters=[config_dir],
            ),
        ]
    )
