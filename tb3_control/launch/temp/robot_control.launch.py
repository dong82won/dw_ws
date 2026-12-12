from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time", default="false")

    robot_description_content = Command(
        [
            "xacro ",
            PathJoinSubstitution(
                [FindPackageShare("tb3_description"), "urdf", "robot.urdf.xacro"]
            ),
        ]
    )
    robot_description = {"robot_description": robot_description_content}

    controllers_config = PathJoinSubstitution(
        [FindPackageShare("tb3_control"), "config", "tb3_controllers.yaml"]
    )
    ekf_config = PathJoinSubstitution(
        [FindPackageShare("tb3_control"), "config", "ekf.yaml"]
    )

    node_robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_description, {"use_sim_time": use_sim_time}],
    )

    # 2. ros2_control_node (Jazzy 표준 Multi-Threaded Executor 수용)
    node_controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, controllers_config],
        output="screen",
    )

    spawn_joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
        ],
        output="screen",
    )

    spawn_diff_drive_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "diff_drive_controller",
            "--controller-manager",
            "/controller_manager",
            "--param-file",
            controllers_config,
            "--controller-manager-timeout",
            "60",
        ],
        output="screen",
    )

    node_ekf = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[ekf_config, {"use_sim_time": use_sim_time}],
    )

    delay_diff_drive_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_joint_state_broadcaster,
            on_exit=[spawn_diff_drive_controller],
        )
    )

    # 3. OpenCR MCU 하드웨어 초기화 보장을 위한 15초 지연
    delayed_spawn_joint_state_broadcaster = TimerAction(
        period=3.0, actions=[spawn_joint_state_broadcaster]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            node_robot_state_publisher,
            node_controller_manager,
            delayed_spawn_joint_state_broadcaster,
            delay_diff_drive_spawner,
            node_ekf,
        ]
    )
