"""V-mark 도킹 스택 (Nav2 opennav_docking + V-mark 검출기).

구성:
  - v_mark_detector : /scan(intensity) -> /v_mark/pose 를 /detected_dock_pose 로 리매핑
  - docking_server  : DockRobot 액션 서버 (v_mark_dock 플러그인), /cmd_vel 발행
  - lifecycle_manager_docking : docking_server 자동 활성화

Nav2 주행(map/AMCL) 없이 odom 프레임에서 동작한다.
도킹 호출 예 (스테이징 위치 주행 생략):
  ros2 action send_goal /dock_robot nav2_msgs/action/DockRobot \
    "{use_dock_id: false, dock_pose: {header: {frame_id: odom}, pose: {position: {x: 1.5}, orientation: {z: 1.0, w: 0.0}}}, dock_type: v_mark_dock, navigate_to_staging_pose: false}"
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("tb3_docking")

    use_sim_time = LaunchConfiguration("use_sim_time")
    detector_config = os.path.join(pkg_share, "config", "v_mark_detector.yaml")
    docking_config = os.path.join(pkg_share, "config", "docking_server.yaml")

    node_detector = Node(
        package="tb3_docking",
        executable="v_mark_detector",
        name="v_mark_detector",
        output="screen",
        parameters=[detector_config, {"use_sim_time": use_sim_time}],
        remappings=[("/v_mark/pose", "/detected_dock_pose")],
    )

    node_docking_server = Node(
        package="opennav_docking",
        executable="opennav_docking",
        name="docking_server",
        output="screen",
        parameters=[docking_config, {"use_sim_time": use_sim_time}],
    )

    node_lifecycle = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_docking",
        output="screen",
        parameters=[docking_config, {"use_sim_time": use_sim_time}],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="시뮬레이션 시간 사용 여부",
            ),
            node_detector,
            node_docking_server,
            node_lifecycle,
        ]
    )
