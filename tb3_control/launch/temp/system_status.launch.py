from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    node_system_status = Node(
        package="tb3_control",
        executable="system_status_node.py",
        name="system_status_node",
        output="screen",
        emulate_tty=True,  # 실시간 콘솔 출력 보장
    )

    return LaunchDescription([node_system_status])
