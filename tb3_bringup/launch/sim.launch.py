"""Gazebo 시뮬레이션 bringup (V-mark 도킹 월드 + TurtleBot3).

구성:
  - tb3_gazebo/tb3_v_mark_sim.launch.py : gz sim, 로봇 스폰, 컨트롤러, /scan·/imu·/clock 브리지
  - tb3_control/custom_teleop.launch.py : 조이스틱 (실물과 동일한 joy_node + custom_joy_teleop_v2)

사용 예:
  ros2 launch tb3_bringup sim.launch.py
  (정리: tb3_gazebo/scripts/stop_sim.sh)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_tb3_gazebo = get_package_share_directory("tb3_gazebo")
    pkg_tb3_control = get_package_share_directory("tb3_control")
    pkg_tb3_bringup = get_package_share_directory("tb3_bringup")

    pkg_tb3_docking = get_package_share_directory("tb3_docking")

    use_rviz = LaunchConfiguration("use_rviz")
    use_docking = LaunchConfiguration("docking")
    rviz_config = os.path.join(pkg_tb3_bringup, "rviz", "sim.rviz")

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_tb3_gazebo, "launch", "tb3_v_mark_sim.launch.py")
        ),
    )

    # 조이스틱 teleop: 시뮬에서도 실물과 같은 /diff_drive_controller/cmd_vel 경로로 주행
    teleop_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_tb3_control, "launch", "custom_teleop.launch.py")
        ),
    )

    # RViz2: 시뮬 시간(/clock) 사용, tb3_bringup/rviz/sim.rviz 사용
    node_rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(use_rviz),
    )

    # V-mark 도킹 스택 (검출기 + docking_server). docking:=true 일 때만 실행
    docking_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_tb3_docking, "launch", "docking.launch.py")
        ),
        launch_arguments={"use_sim_time": "true"}.items(),
        condition=IfCondition(use_docking),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_rviz",
                default_value="true",
                description="RViz2 실행 여부",
            ),
            DeclareLaunchArgument(
                "docking",
                default_value="false",
                description="V-mark 도킹 스택 실행 여부",
            ),
            sim_launch,
            teleop_launch,
            node_rviz,
            docking_launch,
        ]
    )
