"""Gazebo simulation: TurtleBot3 (sim hardware) + V-mark docking world.

Starts gz sim, spawns the robot at the origin, bridges /clock and /scan to ROS 2,
and spawns joint_state_broadcaster and diff_drive_controller (same config as the real robot).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_gazebo = get_package_share_directory("tb3_gazebo")
    pkg_description = get_package_share_directory("tb3_description")

    robot_xacro = os.path.join(pkg_description, "urdf", "robot.urdf.xacro")
    # RSP/RViz용: package:// 메시 경로
    robot_description = ParameterValue(
        Command(["xacro ", robot_xacro, " sim:=true"]), value_type=str
    )
    # Gazebo 스폰용: gz GUI가 읽을 수 있는 절대 경로 메시
    gz_robot_urdf = Command(["xacro ", robot_xacro, " sim:=true mesh_mode:=abs"])

    world_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo, "launch", "v_mark_world.launch.py")
        ),
    )

    node_robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-string",
            gz_robot_urdf,
            "-name",
            "tb3",
            "-x",
            "0.0",
            "-y",
            "0.0",
            "-z",
            "0.02",
        ],
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        output="screen",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
            "/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
        ],
        parameters=[{"use_sim_time": True}],
    )

    spawn_jsb = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager-timeout", "60"],
        output="screen",
    )

    spawn_ddc = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diff_drive_controller", "--controller-manager-timeout", "60"],
        output="screen",
    )

    # /cmd_vel (Twist, teleop_twist_keyboard) -> /diff_drive_controller/cmd_vel (TwistStamped)
    cmd_vel_stamper = Node(
        package="tb3_control",
        executable="cmd_vel_stamper.py",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    return LaunchDescription(
        [
            world_launch,
            node_robot_state_publisher,
            bridge,
            cmd_vel_stamper,
            # Wait for gz to load the world before spawning the robot and controllers
            TimerAction(period=3.0, actions=[spawn_robot]),
            TimerAction(period=6.0, actions=[spawn_jsb]),
            TimerAction(period=8.0, actions=[spawn_ddc]),
        ]
    )
