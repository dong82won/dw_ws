import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_tb3_control = get_package_share_directory("tb3_control")
    pkg_tb3_description = get_package_share_directory("tb3_description")

    use_sim_time = LaunchConfiguration("use_sim_time", default="false")
    use_rviz = LaunchConfiguration("use_rviz", default="true")  # ★ RViz 실행 여부 옵션

    # 1. URDF 로봇 모델 로드
    robot_description_content = Command(
        [
            "xacro ",
            os.path.join(pkg_tb3_description, "urdf", "robot.urdf.xacro"),
        ]
    )
    robot_description = {"robot_description": robot_description_content}

    # 2. 설정 파일 경로 지정
    ros2_controllers_config = os.path.join(
        pkg_tb3_control, "config", "ros2_controllers.yaml"
    )

    ekf_config = os.path.join(pkg_tb3_control, "config", "ekf.yaml")
    rviz_config = os.path.join(
        pkg_tb3_control, "rviz", "control_check.rviz"
    )  # ★ RViz 설정 파일

    # 3. 노드 정의
    node_robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_description, {"use_sim_time": use_sim_time}],
    )

    node_controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            robot_description,
            ros2_controllers_config,
            {"use_sim_time": use_sim_time},
        ],
        output="screen",
    )

    spawn_joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
            "--param-file",
            ros2_controllers_config,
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
            ros2_controllers_config,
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

    # 키보드 텔레옵 중계: /cmd_vel (Twist) -> /diff_drive_controller/cmd_vel (TwistStamped)
    node_cmd_vel_stamper = Node(
        package="tb3_control",
        executable="cmd_vel_stamper.py",
        name="cmd_vel_stamper",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
    )

    # ★ 4. RViz2 노드 정의 (use_rviz가 true일 때만 실행)
    node_rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": use_sim_time}],  # <-- 이 줄을 추가하세요.
        condition=IfCondition(use_rviz),
    )

    # 4. 순차적 제어기 스폰 설정 (controller_manager 기동 후 0.8초 뒤 joint_state_broadcaster 스폰,
    #    이후 spawner 종료 이벤트로 diff_drive_controller 스폰. 하드웨어 활성화는 controller_manager가 처리)
    delayed_spawn_jsb = TimerAction(period=0.8, actions=[spawn_joint_state_broadcaster])

    delay_spawn_ddc = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_joint_state_broadcaster,
            on_exit=[spawn_diff_drive_controller],
        )
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("use_rviz", default_value="true"),
            node_robot_state_publisher,
            node_controller_manager,
            delayed_spawn_jsb,
            delay_spawn_ddc,
            # node_ekf,
            node_cmd_vel_stamper,
            node_rviz,  # ★ RViz2 노드 등록
        ]
    )
