from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    # 1. config/teleop_params.yaml 파라미터 파일 경로 찾기 (ROS 2 표준 방식)
    teleop_config = PathJoinSubstitution(
        [FindPackageShare("tb3_control"), "config", "teleop_params.yaml"]
    )

    node_joy_driver = Node(
        package="joy",
        executable="joy_node",
        name="joy_node",
        parameters=[
            {
                "dev": "/dev/input/js_tb3",
                "deadzone": 0.05,
                "autorepeat_rate": 20.0,
            }
        ],
        output="screen",
    )

    # 3. Custom Joy Teleop 노드 (teleop_params.yaml 적용)
    node_custom_teleop = Node(
        package="tb3_control",
        executable="custom_joy_teleop_v2.py",
        name="custom_joy_teleop",
        parameters=[teleop_config],
        output="screen",
        emulate_tty=True,  # 실시간 콘솔 출력 보장
    )

    return LaunchDescription([node_joy_driver, node_custom_teleop])
