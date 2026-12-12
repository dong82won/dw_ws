#!/usr/bin/env python3
"""
custom_joy_teleop2.py
TurtleBot3 Burger + ROS 2 Jazzy 환경에 최적화된 조이스틱 노드
"""

import rclpy
from geometry_msgs.msg import TwistStamped  # Jazzy 호환을 위해 Stamped 사용
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool  # OpenCR E-STOP 통신용


class CustomJoyTeleop2(Node):
    def __init__(self) -> None:
        super().__init__("custom_joy_teleop2")

        # --- 1. 파라미터 선언 ---
        self.declare_parameter("axis_linear", 1)       # 좌측 스틱 상하 (전진/후진)
        self.declare_parameter("axis_angular", 2)      # 우측 스틱 좌우 (회전) *패드에 따라 2 또는 3일 수 있음
        self.declare_parameter("scale_linear", 1.0)    # 스틱 방향 반전용 스케일
        self.declare_parameter("scale_angular", -1.0)  # 스틱 방향 반전용 스케일

        self.declare_parameter("button_deadman", 4)    # LB (꾹 누르고 있어야 주행)
        self.declare_parameter("button_estop", 5)      # RB (하드웨어 비상 정지)

        self.declare_parameter("button_lin_down", 0)   # A (최대 선속도 감소)
        self.declare_parameter("button_ang_up", 1)     # B (최대 각속도 증가)
        self.declare_parameter("button_ang_down", 2)   # X (최대 각속도 감소)
        self.declare_parameter("button_lin_up", 3)     # Y (최대 선속도 증가)

        self.declare_parameter("initial_max_linear_vel", 0.2)
        self.declare_parameter("initial_max_angular_vel", 0.4)
        self.declare_parameter("linear_step", 0.05)
        self.declare_parameter("angular_step", 0.1)
        self.declare_parameter("alpha_linear", 0.7)
        self.declare_parameter("alpha_angular", 0.7)
        self.declare_parameter("deadzone", 0.05)

        self._load_parameters()
        self.add_on_set_parameters_callback(self.parameter_callback)

        # --- 2. QoS 및 통신 인터페이스 설정 ---
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # 🚀 [핵심 변경 1] Jazzy 컨트롤러가 듣고 있는 올바른 토픽 및 메시지 타입 사용
        self.cmd_vel_pub_ = self.create_publisher(
            TwistStamped, "/diff_drive_controller/cmd_vel", qos_profile
        )

        # 🚀 [핵심 변경 2] OpenCR 하드웨어 긴급 정지 연동
        self.estop_pub_ = self.create_publisher(Bool, "/opencr/estop", qos_profile)

        self.subscription = self.create_subscription(
            Joy, "joy", self.joy_callback, qos_profile
        )

        # --- 3. 내부 상태 변수 ---
        self.ABSOLUTE_MAX_LINEAR = 0.22
        self.ABSOLUTE_MAX_ANGULAR = 2.5

        self.last_buttons: list[int] = []
        self.target_linear_vel = 0.0
        self.target_angular_vel = 0.0
        self.current_linear_vel = 0.0
        self.current_angular_vel = 0.0

        self.last_joy_time = self.get_clock().now()
        self.timeout_sec = 0.5
        self.is_timeout = False
        self.is_estop_active = False

        # 50Hz (0.02초) 제어 루프 타이머
        self.timer = self.create_timer(0.02, self.control_loop_callback)
        self.get_logger().info("Custom Joy Teleop v2 Initialized successfully.")

    def _load_parameters(self) -> None:
        """파라미터 변수 일괄 로드 (Pylance 타입 에러 해결)"""
        # 정수형(int) 파라미터 명시
        self.axis_linear = self.get_parameter("axis_linear").get_parameter_value().integer_value
        self.axis_angular = self.get_parameter("axis_angular").get_parameter_value().integer_value

        self.btn_deadman = self.get_parameter("button_deadman").get_parameter_value().integer_value
        self.btn_estop = self.get_parameter("button_estop").get_parameter_value().integer_value

        self.btn_lin_up = self.get_parameter("button_lin_up").get_parameter_value().integer_value
        self.btn_lin_down = self.get_parameter("button_lin_down").get_parameter_value().integer_value
        self.btn_ang_up = self.get_parameter("button_ang_up").get_parameter_value().integer_value
        self.btn_ang_down = self.get_parameter("button_ang_down").get_parameter_value().integer_value

        # 실수형(float) 파라미터 명시
        self.scale_linear = self.get_parameter("scale_linear").get_parameter_value().double_value
        self.scale_angular = self.get_parameter("scale_angular").get_parameter_value().double_value

        self.max_linear_vel = self.get_parameter("initial_max_linear_vel").get_parameter_value().double_value
        self.max_angular_vel = self.get_parameter("initial_max_angular_vel").get_parameter_value().double_value
        self.linear_step = self.get_parameter("linear_step").get_parameter_value().double_value
        self.angular_step = self.get_parameter("angular_step").get_parameter_value().double_value
        self.alpha_linear = self.get_parameter("alpha_linear").get_parameter_value().double_value
        self.alpha_angular = self.get_parameter("alpha_angular").get_parameter_value().double_value
        self.deadzone = self.get_parameter("deadzone").get_parameter_value().double_value

    def parameter_callback(self, params: list) -> SetParametersResult:
        """ros2 param set 명령으로 런타임 파라미터 변경 지원"""
        for param in params:
            if hasattr(self, param.name):
                setattr(self, param.name, param.value)
        return SetParametersResult(successful=True)

    def joy_callback(self, msg: Joy) -> None:
        self.last_joy_time = self.get_clock().now()

        if self.is_timeout:
            self.get_logger().info("Joystick signal restored.")
            self.is_timeout = False

        if len(self.last_buttons) != len(msg.buttons):
            self.last_buttons = [0] * len(msg.buttons)

        # --- 1. 최대 속도 동적 변경 (Y/A, B/X 버튼) ---
        if len(msg.buttons) > self.btn_lin_up and msg.buttons[self.btn_lin_up] == 1 and self.last_buttons[self.btn_lin_up] == 0:
            self.max_linear_vel = min(self.ABSOLUTE_MAX_LINEAR, self.max_linear_vel + self.linear_step)
            self.get_logger().info(f"Max Linear Speed UP: {self.max_linear_vel:.2f} m/s")

        elif len(msg.buttons) > self.btn_lin_down and msg.buttons[self.btn_lin_down] == 1 and self.last_buttons[self.btn_lin_down] == 0:
            self.max_linear_vel = max(0.0, self.max_linear_vel - self.linear_step)
            self.get_logger().info(f"Max Linear Speed DOWN: {self.max_linear_vel:.2f} m/s")

        if len(msg.buttons) > self.btn_ang_up and msg.buttons[self.btn_ang_up] == 1 and self.last_buttons[self.btn_ang_up] == 0:
            self.max_angular_vel = min(self.ABSOLUTE_MAX_ANGULAR, self.max_angular_vel + self.angular_step)
            self.get_logger().info(f"Max Angular Speed UP: {self.max_angular_vel:.2f} rad/s")

        elif len(msg.buttons) > self.btn_ang_down and msg.buttons[self.btn_ang_down] == 1 and self.last_buttons[self.btn_ang_down] == 0:
            self.max_angular_vel = max(0.0, self.max_angular_vel - self.angular_step)
            self.get_logger().info(f"Max Angular Speed DOWN: {self.max_angular_vel:.2f} rad/s")

        self.last_buttons = list(msg.buttons)

        # --- 2. 하드웨어 E-STOP 토픽 발행 ---
        is_estop = len(msg.buttons) > self.btn_estop and msg.buttons[self.btn_estop] == 1
        is_deadman = len(msg.buttons) > self.btn_deadman and msg.buttons[self.btn_deadman] == 1

        if is_estop != self.is_estop_active:
            self.is_estop_active = is_estop
            estop_msg = Bool()
            estop_msg.data = is_estop
            self.estop_pub_.publish(estop_msg)

        # --- 3. 주행 제어 로직 ---
        if is_estop:
            self.target_linear_vel = 0.0
            self.target_angular_vel = 0.0
            self.get_logger().warn("E-STOP ACTIVATED! Hardware Torque OFF", throttle_duration_sec=1.0)

        elif is_deadman:
            # 설정된 축과 스케일(방향 반전)을 적용하여 조이스틱 값을 읽음
            raw_linear = msg.axes[self.axis_linear] * self.scale_linear if len(msg.axes) > self.axis_linear else 0.0
            raw_angular = msg.axes[self.axis_angular] * self.scale_angular if len(msg.axes) > self.axis_angular else 0.0

            clean_linear = self.apply_deadzone_and_rescale(raw_linear)
            clean_angular = self.apply_deadzone_and_rescale(raw_angular)

            self.target_linear_vel = clean_linear * self.max_linear_vel
            self.target_angular_vel = clean_angular * self.max_angular_vel

        else:
            self.target_linear_vel = 0.0
            self.target_angular_vel = 0.0

    def apply_deadzone_and_rescale(self, raw_value: float) -> float:
        if abs(raw_value) < self.deadzone:
            return 0.0
        sign = 1.0 if raw_value > 0 else -1.0
        return sign * (abs(raw_value) - self.deadzone) / (1.0 - self.deadzone)

    def control_loop_callback(self) -> None:
        # Watchdog: 일정 시간 조이스틱 신호가 없으면 안전하게 0으로 초기화
        elapsed_time = (self.get_clock().now() - self.last_joy_time).nanoseconds / 1e9
        if elapsed_time > self.timeout_sec:
            if not self.is_timeout:
                self.get_logger().warn("Joystick timeout! Stopping robot.")
                self.is_timeout = True
            self.target_linear_vel = 0.0
            self.target_angular_vel = 0.0

        # Low-pass Filter: 급격한 가속/감속 방지
        diff_linear = self.target_linear_vel - self.current_linear_vel
        diff_angular = self.target_angular_vel - self.current_angular_vel

        self.current_linear_vel += (
            diff_linear * self.alpha_linear if abs(diff_linear) >= 0.005 else diff_linear
        )
        self.current_angular_vel += (
            diff_angular * self.alpha_angular if abs(diff_angular) >= 0.005 else diff_angular
        )

        # 🚀 [핵심 변경 3] TwistStamped 패킹 및 퍼블리시
        stamp_msg = TwistStamped()
        stamp_msg.header.stamp = self.get_clock().now().to_msg()
        stamp_msg.header.frame_id = "base_link" # 또는 base_footprint

        stamp_msg.twist.linear.x = self.current_linear_vel
        stamp_msg.twist.angular.z = self.current_angular_vel

        self.cmd_vel_pub_.publish(stamp_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CustomJoyTeleop2()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Teleop Node Stopped.")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
