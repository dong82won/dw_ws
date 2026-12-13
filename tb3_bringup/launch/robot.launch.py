"""실물 TurtleBot3 bringup.

구성:
  - tb3_control/tb3_control.launch.py : OpenCR 하드웨어(ros2_control), 컨트롤러, cmd_vel_stamper, RViz
  - ld08_driver/ld08.launch.py        : LD08 라이다 (/scan)
  - tb3_control/custom_teleop.launch.py : 조이스틱 (joy_node + custom_joy_teleop_v2)

사용 예:
  ros2 launch tb3_bringup robot.launch.py
  ros2 launch tb3_bringup robot.launch.py use_rviz:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_tb3_control = get_package_share_directory("tb3_control")
    pkg_ld08 = get_package_share_directory("ld08_driver")

    use_rviz = LaunchConfiguration("use_rviz")

    control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_tb3_control, "launch", "tb3_control.launch.py")
        ),
        launch_arguments={
            "use_sim_time": "false",
            "use_rviz": use_rviz,
        }.items(),
    )

    lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ld08, "launch", "ld08.launch.py")
        ),
    )

    teleop_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_tb3_control, "launch", "custom_teleop.launch.py")
        ),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_rviz",
                default_value="true",
                description="RViz2 실행 여부",
            ),
            control_launch,
            lidar_launch,
            teleop_launch,
        ]
    )
