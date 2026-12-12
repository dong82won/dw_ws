import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_dir = get_package_share_directory("tb3_description")
    xacro_file = os.path.join(pkg_dir, "urdf", "robot.urdf.xacro")
    rviz_config_file = os.path.join(pkg_dir, "rviz", "model_preview.rviz")

    use_sim_time = LaunchConfiguration("use_sim_time", default="false")

    # Xacro 파싱하여 XML 텍스트 추출
    robot_description = ParameterValue(Command(["xacro ", xacro_file]), value_type=str)

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use simulation clock if true",
            ),
            # 1. robot_state_publisher (URDF 파싱 및 /tf 좌표계 발행)
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[
                    {
                        "robot_description": robot_description,
                        "use_sim_time": use_sim_time,
                    }
                ],
            ),
            # 2. joint_state_publisher_gui (슬라이더 조작용 테스트 GUI)
            Node(
                package="joint_state_publisher_gui",
                executable="joint_state_publisher_gui",
                name="joint_state_publisher_gui",
                output="screen",
            ),
            # # 3. RViz2 시각화 노드
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="screen",
                arguments=["-d", rviz_config_file],
            ),
        ]
    )
